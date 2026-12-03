#include "asv_fsm/buoy_gate_fsm.hpp"

#include <algorithm>
#include <cmath>

namespace asv_fsm
{

BuoyGateFsm::BuoyGateFsm(const FsmConfig & config)
: config_(config)
{
}

void BuoyGateFsm::reset()
{
  state_ = (mission_state_ == MissionState::NAVIGATING_BUOYS) ?
    BuoyState::SEARCHING : BuoyState::STANDBY;
  gate_count_ = 0;
  clearLocks();
  retired_gates_.clear();
  last_session_.clear();
  last_obs_time_sec_ = -1.0;
  clear_heading_captured_ = false;
  clear_elapsed_sec_ = 0.0;
  turn_started_sec_ = 0.0;
  turn_target_heading_deg_ = 0.0;
  stable_heading_samples_ = 0;
  maneuver_fault_ = false;
  last_cmd_ = TwistCommand::stop();
}

void BuoyGateFsm::syncMission(MissionState mission_state, uint32_t run_id)
{
  const bool run_changed = (run_id != active_run_id_);
  mission_state_ = mission_state;

  if (run_changed) {
    active_run_id_ = run_id;
    reset();
    return;
  }

  if (mission_state_ != MissionState::NAVIGATING_BUOYS) {
    if (state_ != BuoyState::STANDBY && state_ != BuoyState::FINISHED) {
      state_ = BuoyState::STANDBY;
      last_cmd_ = TwistCommand::stop();
    }
    return;
  }

  // Mission is NAVIGATING_BUOYS and we were in STANDBY -> activate!
  if (state_ == BuoyState::STANDBY) {
    if (gate_count_ >= config_.total_buoy_pairs) {
      state_ = BuoyState::FINISHED;
    } else {
      enterSearching();
    }
  }
}

void BuoyGateFsm::onHeading(double heading_deg, double now_sec)
{
  if (!std::isfinite(heading_deg)) {
    has_heading_ = false;
    return;
  }
  heading_deg_ = heading_deg;
  has_heading_ = true;
  last_heading_time_sec_ = now_sec;

  if (state_ == BuoyState::BLIND_CORNERING_ARC || state_ == BuoyState::TURN_STABILIZING) {
    const double err = std::abs(wrapDegrees(turn_target_heading_deg_ - heading_deg_));
    if (err <= config_.turn_heading_tolerance_deg) {
      ++stable_heading_samples_;
      if (state_ == BuoyState::BLIND_CORNERING_ARC) {
        state_ = BuoyState::TURN_STABILIZING;
      }
    } else {
      stable_heading_samples_ = 0;
      if (state_ == BuoyState::TURN_STABILIZING) {
        state_ = BuoyState::BLIND_CORNERING_ARC;
      }
    }
  }
}

bool BuoyGateFsm::isRetired(const GateObservation & obs, double now_sec) const
{
  for (const auto & entry : retired_gates_) {
    if (now_sec - entry.retired_at_sec > config_.passed_gate_suppression_s) {
      continue;
    }
    if (!obs.tracker_session.empty() && obs.tracker_session == entry.session) {
      if ((obs.red_id >= 0 && obs.red_id == entry.red_id) ||
        (obs.green_id >= 0 && obs.green_id == entry.green_id))
      {
        return true;
      }
    }
  }
  return false;
}

void BuoyGateFsm::pruneRetired(double now_sec)
{
  retired_gates_.erase(
    std::remove_if(
      retired_gates_.begin(), retired_gates_.end(),
      [&](const RetiredGate & e) {
        return (now_sec - e.retired_at_sec) > config_.passed_gate_suppression_s;
      }),
    retired_gates_.end());
}

bool BuoyGateFsm::isNearGate(const GateObservation & obs) const
{
  // Prefer OAK-D Lite stereo depth when available (> 0).
  if (obs.gate_depth_m > 0.0 && std::isfinite(obs.gate_depth_m)) {
    return obs.gate_depth_m <= config_.pass_depth_threshold_m;
  }
  // Fallback to 2D pixel radius when depth is unavailable.
  return obs.red_radius_px >= config_.pass_radius_threshold_px &&
         obs.green_radius_px >= config_.pass_radius_threshold_px;
}

bool BuoyGateFsm::isSameGate(const GateObservation & a, const GateObservation & b) const
{
  if (!a.valid || !b.valid) {
    return false;
  }
  if (!a.tracker_session.empty() || !b.tracker_session.empty()) {
    return a.tracker_session == b.tracker_session &&
           a.red_id >= 0 && a.green_id >= 0 &&
           a.red_id == b.red_id && a.green_id == b.green_id;
  }
  return true;
}

bool BuoyGateFsm::isManeuverState() const
{
  return state_ == BuoyState::CLEARING_GATE ||
         state_ == BuoyState::BLIND_CORNERING_ARC ||
         state_ == BuoyState::TURN_STABILIZING;
}

void BuoyGateFsm::clearLocks()
{
  has_lock_ = false;
  locked_gate_ = GateObservation{};
  pending_gate_ = GateObservation{};
  candidate_confirm_count_ = 0;
  preemption_confirm_count_ = 0;
  approach_lost_frames_ = 0;
  pass_lost_frames_ = 0;
  passing_elapsed_sec_ = 0.0;
}

void BuoyGateFsm::enterSearching()
{
  clearLocks();
  state_ = BuoyState::SEARCHING;
}

TwistCommand BuoyGateFsm::computeApproachCmd(double error_x) const
{
  const double err = std::clamp(error_x, -1.0, 1.0);
  const double angular = std::clamp(
    -config_.heading_kp * err, -config_.max_yaw_rate, config_.max_yaw_rate);
  const double speed_factor = std::max(0.2, 1.0 - std::abs(err) * config_.speed_reduction_factor);
  const double linear = config_.max_linear_speed * speed_factor;
  return TwistCommand{linear, angular};
}

void BuoyGateFsm::markGatePassed(double now_sec)
{
  ++gate_count_;
  if (has_lock_) {
    retired_gates_.push_back(RetiredGate{
      locked_gate_.tracker_session, locked_gate_.red_id, locked_gate_.green_id, now_sec});
  }
  clearLocks();

  if (gate_count_ >= config_.total_buoy_pairs) {
    state_ = BuoyState::FINISHED;
    last_cmd_ = TwistCommand::stop();
    return;
  }

  // Gate 3 & Gate 7 special 90-deg cornering maneuver.
  if (gate_count_ == 3 || gate_count_ == 7) {
    clear_heading_captured_ = false;
    clear_elapsed_sec_ = 0.0;
    stable_heading_samples_ = 0;
    preemption_confirm_count_ = 0;
    if (config_.use_blind_arc_preemption && config_.gate_clear_time_s <= 0.0) {
      turn_started_sec_ = now_sec;
      if (has_heading_) {
        turn_target_heading_deg_ = compassTargetHeading(
          heading_deg_, config_.turn_angle_deg, config_.course_layout);
      }
      state_ = BuoyState::BLIND_CORNERING_ARC;
    } else {
      state_ = BuoyState::CLEARING_GATE;
    }
    last_cmd_ = TwistCommand::stop();
    return;
  }

  enterSearching();
}

void BuoyGateFsm::onGateObservation(const GateObservation & obs, double now_sec)
{
  if (mission_state_ != MissionState::NAVIGATING_BUOYS) {
    return;
  }

  last_obs_time_sec_ = now_sec;

  // Tracker session restart ends active lock explicitly without incrementing gate_count.
  if (!obs.tracker_session.empty() && !last_session_.empty() &&
    obs.tracker_session != last_session_)
  {
    if (state_ == BuoyState::APPROACHING || state_ == BuoyState::PASSING) {
      enterSearching();
      last_cmd_ = TwistCommand::stop();
    } else {
      pending_gate_ = GateObservation{};
      candidate_confirm_count_ = 0;
    }
  }
  if (!obs.tracker_session.empty()) {
    last_session_ = obs.tracker_session;
  }

  switch (state_) {
    case BuoyState::STANDBY:
    case BuoyState::FINISHED:
    case BuoyState::FAULT_STOP:
      return;

    case BuoyState::SEARCHING: {
      if (obs.valid && !isRetired(obs, now_sec)) {
        if (isSameGate(obs, pending_gate_)) {
          ++candidate_confirm_count_;
        } else {
          candidate_confirm_count_ = 1;
        }
        pending_gate_ = obs;

        if (candidate_confirm_count_ >= config_.candidate_confirm_frames) {
          locked_gate_ = obs;
          has_lock_ = true;
          approach_lost_frames_ = 0;
          state_ = BuoyState::APPROACHING;
          last_cmd_ = computeApproachCmd(obs.horizontal_error);
          return;
        }
      } else {
        candidate_confirm_count_ = 0;
        pending_gate_ = GateObservation{};
      }
      const double search_v = (gate_count_ == 0) ?
        config_.first_gate_search_speed : config_.search_linear_speed;
      last_cmd_ = TwistCommand{search_v, 0.0};
      break;
    }

    case BuoyState::APPROACHING: {
      const bool full_match = obs.valid && isSameGate(obs, locked_gate_);
      const int visible_count = static_cast<int>(obs.red_visible) +
        static_cast<int>(obs.green_visible);

      if (full_match) {
        locked_gate_ = obs;
        approach_lost_frames_ = 0;
        if (isNearGate(obs)) {
          pass_lost_frames_ = 0;
          passing_elapsed_sec_ = 0.0;
          state_ = BuoyState::PASSING;
          last_cmd_ = TwistCommand{config_.passing_linear_speed, 0.0};
        } else {
          last_cmd_ = computeApproachCmd(obs.horizontal_error);
        }
      } else {
        ++approach_lost_frames_;
        const int limit = (visible_count == 1) ?
          config_.partial_gate_recovery_frames : config_.approaching_lost_frames_tolerance;
        if (approach_lost_frames_ >= limit) {
          enterSearching();
          last_cmd_ = TwistCommand::stop();
        } else if (visible_count == 1) {
          const double rec_w = std::clamp(
            -config_.heading_kp * obs.horizontal_error,
            -config_.recovery_yaw_rate, config_.recovery_yaw_rate);
          last_cmd_ = TwistCommand{config_.recovery_linear_speed, rec_w};
        } else {
          const double hold_w = std::clamp(
            last_cmd_.angular_z, -config_.recovery_yaw_rate, config_.recovery_yaw_rate);
          last_cmd_ = TwistCommand{0.0, hold_w};
        }
      }
      break;
    }

    case BuoyState::PASSING: {
      const bool full_match = obs.valid && isSameGate(obs, locked_gate_);
      const int visible_count = static_cast<int>(obs.red_visible) +
        static_cast<int>(obs.green_visible);

      if (full_match) {
        locked_gate_ = obs;
      }

      // Metric exit trigger if OAK-D Lite / EKF provides X_rel < 0 directly.
      if (obs.has_metric_pose && obs.gate_x_rel_m < 0.0 &&
        passing_elapsed_sec_ >= config_.min_passing_duration_s)
      {
        markGatePassed(now_sec);
        return;
      }

      if (visible_count == 0) {
        ++pass_lost_frames_;
      } else {
        pass_lost_frames_ = 0;
      }

      last_cmd_ = TwistCommand{config_.passing_linear_speed, 0.0};

      // Anti-wave-occlusion: require both lost frames AND minimum passing duration.
      if (pass_lost_frames_ >= config_.lost_frames_for_pass &&
        passing_elapsed_sec_ >= config_.min_passing_duration_s)
      {
        markGatePassed(now_sec);
      }
      break;
    }

    case BuoyState::CLEARING_GATE:
      // Wait for clearing before acquiring next gate.
      break;

    case BuoyState::BLIND_CORNERING_ARC:
    case BuoyState::TURN_STABILIZING: {
      // Visual Preemption: if Gate 4/8 is visibly confirmed, preempt blind arc immediately!
      if (config_.use_blind_arc_preemption && obs.valid && !isRetired(obs, now_sec)) {
        if (isSameGate(obs, pending_gate_)) {
          ++preemption_confirm_count_;
        } else {
          preemption_confirm_count_ = 1;
        }
        pending_gate_ = obs;

        if (preemption_confirm_count_ >= config_.preemption_confirm_frames) {
          locked_gate_ = obs;
          has_lock_ = true;
          approach_lost_frames_ = 0;
          state_ = BuoyState::APPROACHING;
          last_cmd_ = computeApproachCmd(obs.horizontal_error);
        }
      } else {
        preemption_confirm_count_ = 0;
      }
      break;
    }
  }
}

TwistCommand BuoyGateFsm::update(double dt_sec, double now_sec)
{
  const double dt = std::clamp(dt_sec, 0.0, 0.25);
  pruneRetired(now_sec);

  if (mission_state_ != MissionState::NAVIGATING_BUOYS ||
    state_ == BuoyState::STANDBY ||
    state_ == BuoyState::FINISHED ||
    state_ == BuoyState::FAULT_STOP)
  {
    last_cmd_ = TwistCommand::stop();
    return last_cmd_;
  }

  if (state_ == BuoyState::PASSING) {
    passing_elapsed_sec_ += dt;
  }

  if (!isManeuverState()) {
    // Watchdog: stale OAK-D / detector input stops motion & releases lock.
    if (last_obs_time_sec_ < 0.0 || (now_sec - last_obs_time_sec_) > config_.detection_timeout_s) {
      if (state_ == BuoyState::APPROACHING || state_ == BuoyState::PASSING) {
        enterSearching();
      }
      candidate_confirm_count_ = 0;
      pending_gate_ = GateObservation{};
      last_cmd_ = TwistCommand::stop();
    }
    return last_cmd_;
  }

  // Maneuver states depend on Holybro M10 compass heading freshness.
  if (maneuver_fault_ || !has_heading_ || last_heading_time_sec_ < 0.0 ||
    (now_sec - last_heading_time_sec_) > config_.heading_timeout_s)
  {
    stable_heading_samples_ = 0;
    last_cmd_ = TwistCommand::stop();
    return last_cmd_;
  }

  if (state_ == BuoyState::CLEARING_GATE) {
    if (!clear_heading_captured_) {
      clear_heading_deg_ = heading_deg_;
      clear_heading_captured_ = true;
    }
    clear_elapsed_sec_ += dt;
    const double err = wrapDegrees(clear_heading_deg_ - heading_deg_);
    const double w = std::clamp(
      -config_.clear_heading_kp * err, -config_.turn_angular_command, config_.turn_angular_command);
    last_cmd_ = TwistCommand{config_.clear_forward_speed, w};

    if (clear_elapsed_sec_ >= config_.gate_clear_time_s) {
      turn_target_heading_deg_ = compassTargetHeading(
        heading_deg_, config_.turn_angle_deg, config_.course_layout);
      turn_started_sec_ = now_sec;
      stable_heading_samples_ = 0;
      preemption_confirm_count_ = 0;
      state_ = BuoyState::BLIND_CORNERING_ARC;
      last_cmd_ = TwistCommand::stop();
    }
    return last_cmd_;
  }

  // Turn timeout watchdog -> latched FAULT_STOP
  if ((now_sec - turn_started_sec_) > config_.turn_timeout_s) {
    maneuver_fault_ = true;
    state_ = BuoyState::FAULT_STOP;
    last_cmd_ = TwistCommand::stop();
    return last_cmd_;
  }

  if (state_ == BuoyState::TURN_STABILIZING) {
    const double err = wrapDegrees(turn_target_heading_deg_ - heading_deg_);
    const double w = std::clamp(
      -config_.clear_heading_kp * err, -config_.turn_angular_command, config_.turn_angular_command);
    last_cmd_ = TwistCommand{0.0, w};

    if (stable_heading_samples_ >= config_.turn_stable_samples) {
      enterSearching();
      last_cmd_ = TwistCommand::stop();
    }
    return last_cmd_;
  }

  // BLIND_CORNERING_ARC: turn along arc toward target heading
  const double err = wrapDegrees(turn_target_heading_deg_ - heading_deg_);
  const double w = (err > 0.0) ? -config_.turn_angular_command : config_.turn_angular_command;
  last_cmd_ = TwistCommand{config_.turn_forward_speed, w};
  return last_cmd_;
}

}  // namespace asv_fsm
