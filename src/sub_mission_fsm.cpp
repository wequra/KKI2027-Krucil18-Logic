#include "asv_fsm/sub_mission_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace asv_fsm
{

SubMissionFsm::SubMissionFsm(SubMissionMode mode, const FsmConfig & config)
: mode_(mode), config_(config)
{
}

MissionState SubMissionFsm::requiredMissionState() const
{
  switch (mode_) {
    case SubMissionMode::UNDERWATER: return MissionState::UNDERWATER_IMAGING;
    case SubMissionMode::SURFACE: return MissionState::SURFACE_IMAGING;
    case SubMissionMode::DOCKING: return MissionState::DOCKING;
  }
  return MissionState::IDLE;
}

double SubMissionFsm::searchTimeoutSec() const
{
  switch (mode_) {
    case SubMissionMode::UNDERWATER: return config_.uw_search_timeout_s;
    case SubMissionMode::SURFACE: return config_.surface_search_timeout_s;
    case SubMissionMode::DOCKING: return config_.docking_search_timeout_s;
  }
  return 15.0;
}

void SubMissionFsm::reset()
{
  state_ = SubMissionState::INACTIVE;
  latest_obs_ = TargetObservation{};
  consistent_hits_ = 0;
  near_seen_ = false;
  capture_emitted_ = false;
  active_started_sec_ = 0.0;
  stabilize_started_sec_ = -1.0;
}

void SubMissionFsm::syncMission(MissionState mission_state, uint32_t run_id, double now_sec)
{
  const bool run_changed = (run_id != active_run_id_);
  const bool state_changed = (mission_state != mission_state_);
  mission_state_ = mission_state;

  if (run_changed) {
    active_run_id_ = run_id;
    reset();
  }

  if (mission_state_ != requiredMissionState()) {
    if (state_ != SubMissionState::INACTIVE) {
      reset();
    }
    return;
  }

  if (state_changed || state_ == SubMissionState::INACTIVE) {
    reset();
    active_started_sec_ = now_sec;
    state_ = SubMissionState::SEARCHING;
  }
}

void SubMissionFsm::onTargetObservation(const TargetObservation & obs)
{
  latest_obs_ = obs;
  if (obs.detected) {
    ++consistent_hits_;
  } else {
    consistent_hits_ = 0;
  }
}

SubMissionOutput SubMissionFsm::update(double now_sec)
{
  SubMissionOutput out;
  out.run_id = active_run_id_;

  if (mission_state_ != requiredMissionState() || state_ == SubMissionState::INACTIVE) {
    out.cmd = TwistCommand::stop();
    return out;
  }

  // Keep asserting phase_done until Level-1 acknowledges and transitions state!
  if (state_ == SubMissionState::COMPLETED ||
    state_ == SubMissionState::FALLBACK_COMPLETED ||
    state_ == SubMissionState::TIMED_OUT)
  {
    out.cmd = TwistCommand::stop();
    out.phase_done = true;
    out.capture_is_fallback = (state_ == SubMissionState::FALLBACK_COMPLETED);
    return out;
  }

  const double elapsed = std::max(0.0, now_sec - active_started_sec_);
  switch (mode_) {
    case SubMissionMode::UNDERWATER: return stepUnderwater(now_sec, elapsed);
    case SubMissionMode::SURFACE: return stepSurface(now_sec, elapsed);
    case SubMissionMode::DOCKING: return stepDocking(now_sec, elapsed);
  }
  return out;
}

SubMissionOutput SubMissionFsm::stepUnderwater(double now_sec, double elapsed_sec)
{
  SubMissionOutput out;
  out.run_id = active_run_id_;

  if (latest_obs_.detected && consistent_hits_ >= config_.uw_consistent_frames) {
    const double err = latest_obs_.horizontal_error;
    if (std::abs(err) > config_.sub_center_tolerance) {
      state_ = SubMissionState::APPROACHING;
      stabilize_started_sec_ = -1.0;
      out.cmd = TwistCommand{0.03, -0.25 * err};
      return out;
    }

    state_ = SubMissionState::STABILIZING;
    if (stabilize_started_sec_ < 0.0) {
      stabilize_started_sec_ = now_sec;
    }
    out.cmd = TwistCommand::stop();

    if ((now_sec - stabilize_started_sec_) >= config_.sub_stabilize_s &&
      latest_obs_.has_valid_frame)
    {
      state_ = SubMissionState::COMPLETED;
      out.request_capture_image = !capture_emitted_;
      capture_emitted_ = true;
      out.phase_done = true;
    }
    return out;
  }

  if (elapsed_sec >= searchTimeoutSec()) {
    state_ = SubMissionState::STABILIZING;
    if (stabilize_started_sec_ < 0.0) {
      stabilize_started_sec_ = now_sec;
    }
    out.cmd = TwistCommand::stop();
    if ((now_sec - stabilize_started_sec_) >= config_.sub_stabilize_s &&
      latest_obs_.has_valid_frame)
    {
      state_ = SubMissionState::FALLBACK_COMPLETED;
      out.request_capture_image = !capture_emitted_;
      capture_emitted_ = true;
      out.capture_is_fallback = true;
      out.phase_done = true;
    }
    return out;
  }

  state_ = SubMissionState::SEARCHING;
  stabilize_started_sec_ = -1.0;
  const int phase = static_cast<int>(elapsed_sec / 2.0) % 2;
  const double osc_w = (phase == 0) ? config_.sub_search_angular : -config_.sub_search_angular;
  out.cmd = TwistCommand{config_.sub_search_linear, osc_w};
  return out;
}

SubMissionOutput SubMissionFsm::stepSurface(double now_sec, double elapsed_sec)
{
  SubMissionOutput out;
  out.run_id = active_run_id_;

  if (!latest_obs_.detected) {
    state_ = SubMissionState::SEARCHING;
    out.cmd = near_seen_ ?
      TwistCommand::stop() : TwistCommand{config_.sub_search_linear, config_.sub_search_angular};

    if (elapsed_sec >= searchTimeoutSec()) {
      state_ = SubMissionState::STABILIZING;
      if (stabilize_started_sec_ < 0.0) {
        stabilize_started_sec_ = now_sec;
      }
      out.cmd = TwistCommand::stop();
      if ((now_sec - stabilize_started_sec_) >= config_.sub_stabilize_s &&
        latest_obs_.has_valid_frame)
      {
        state_ = SubMissionState::FALLBACK_COMPLETED;
        out.request_capture_image = !capture_emitted_;
        capture_emitted_ = true;
        out.capture_is_fallback = true;
        out.phase_done = true;
      }
    }
    return out;
  }

  const double ratio = latest_obs_.width_ratio;
  const double err = latest_obs_.horizontal_error;
  if (ratio >= std::min(config_.surface_capture_width_ratio * 0.75, 0.18)) {
    near_seen_ = true;
  }

  if (ratio >= config_.surface_capture_width_ratio &&
    std::abs(err) <= config_.sub_center_tolerance)
  {
    state_ = SubMissionState::STABILIZING;
    if (stabilize_started_sec_ < 0.0) {
      stabilize_started_sec_ = now_sec;
    }
    out.cmd = TwistCommand::stop();
    if ((now_sec - stabilize_started_sec_) >= config_.sub_stabilize_s &&
      latest_obs_.has_valid_frame)
    {
      state_ = SubMissionState::COMPLETED;
      out.request_capture_image = !capture_emitted_;
      capture_emitted_ = true;
      out.phase_done = true;
    }
    return out;
  }

  state_ = SubMissionState::APPROACHING;
  stabilize_started_sec_ = -1.0;
  const double v = (std::abs(err) <= 0.35 && ratio < config_.surface_capture_width_ratio) ?
    0.12 : 0.0;
  out.cmd = TwistCommand{v, -0.35 * err};
  return out;
}

SubMissionOutput SubMissionFsm::stepDocking(double now_sec, double elapsed_sec)
{
  (void)now_sec;
  SubMissionOutput out;
  out.run_id = active_run_id_;

  if (!latest_obs_.detected) {
    // Improved vs KKI 2026: bounded slow sweep + timeout instead of infinite freeze.
    if (elapsed_sec >= searchTimeoutSec()) {
      state_ = SubMissionState::TIMED_OUT;
      out.cmd = TwistCommand::stop();
      out.phase_done = true;
      return out;
    }
    state_ = SubMissionState::SEARCHING;
    // Differential thrust T200 allows gentle in-place pivot scan to find blue dock.
    out.cmd = TwistCommand{0.0, config_.sub_search_angular};
    return out;
  }

  const double ratio = latest_obs_.width_ratio;
  const double err = latest_obs_.horizontal_error;
  const bool depth_contact = (latest_obs_.depth_m > 0.0 &&
    std::isfinite(latest_obs_.depth_m) &&
    latest_obs_.depth_m <= config_.dock_contact_depth_m);

  if (depth_contact || ratio >= config_.dock_contact_width_ratio) {
    state_ = SubMissionState::COMPLETED;
    out.cmd = TwistCommand::stop();
    out.phase_done = true;
    return out;
  }

  state_ = SubMissionState::APPROACHING;
  double speed = config_.max_linear_speed * 0.65;
  if (ratio >= config_.dock_near_width_ratio) {
    speed = config_.max_linear_speed * config_.dock_near_speed_ratio;
  }
  if (ratio >= config_.dock_contact_width_ratio * 0.75) {
    speed = config_.max_linear_speed * config_.dock_final_speed_ratio;
  }
  const double v = (std::abs(err) < 0.40) ? speed : 0.0;
  out.cmd = TwistCommand{v, -0.40 * err};
  return out;
}

}  // namespace asv_fsm
