#include "asv_fsm/command_mux.hpp"

#include <algorithm>
#include <cmath>

namespace asv_fsm
{

CommandMux::CommandMux(const FsmConfig & config)
: config_(config)
{
}

void CommandMux::updateMissionState(MissionState state, double now_sec)
{
  last_mission_state_sec_ = now_sec;
  if (state != mission_state_) {
    mission_state_ = state;
    // Enforce neutral stop on every state ownership handoff.
    handoff_neutral_pending_ = true;
  }
}

void CommandMux::submitCommand(CommandSource source, const TwistCommand & cmd, double now_sec)
{
  const size_t idx = static_cast<size_t>(source);
  if (idx >= slots_.size()) {
    return;
  }
  if (!cmd.isFinite()) {
    slots_[idx].valid = false;
    return;
  }
  slots_[idx] = TimedCommand{true, cmd, now_sec};
}

TwistCommand CommandMux::selectCommand(double now_sec, bool estop_active)
{
  if (estop_active) {
    return TwistCommand::stop();
  }

  if (handoff_neutral_pending_) {
    handoff_neutral_pending_ = false;
    return TwistCommand::stop();
  }

  if (last_mission_state_sec_ < 0.0 ||
    (now_sec - last_mission_state_sec_) > config_.mux_mission_state_timeout_s)
  {
    return TwistCommand::stop();
  }

  CommandSource active_source = CommandSource::COUNT;
  switch (mission_state_) {
    case MissionState::NAVIGATING_BUOYS: active_source = CommandSource::BUOY; break;
    case MissionState::UNDERWATER_IMAGING: active_source = CommandSource::UNDERWATER; break;
    case MissionState::SURFACE_IMAGING: active_source = CommandSource::SURFACE; break;
    case MissionState::DOCKING: active_source = CommandSource::DOCKING; break;
    default:
      return TwistCommand::stop();
  }

  const auto & slot = slots_[static_cast<size_t>(active_source)];
  if (!slot.valid || !slot.cmd.isFinite() ||
    (now_sec - slot.timestamp_sec) > config_.mux_command_timeout_s)
  {
    return TwistCommand::stop();
  }

  return slot.cmd;
}

uint16_t CommandMux::normToPwmWithDeadband(double norm) const
{
  const double clamped = std::clamp(norm, -1.0, 1.0);
  if (std::abs(clamped) < 1e-4) {
    return config_.pwm_trim;
  }

  const double deadband = static_cast<double>(config_.esc_deadband_us);
  if (clamped > 0.0) {
    const double span = std::max(
      0.0, static_cast<double>(config_.pwm_max - config_.pwm_trim) - deadband);
    const double pwm = static_cast<double>(config_.pwm_trim) + deadband + clamped * span;
    return static_cast<uint16_t>(std::lround(
      std::clamp(pwm, static_cast<double>(config_.pwm_trim), static_cast<double>(config_.pwm_max))));
  }

  const double span = std::max(
    0.0, static_cast<double>(config_.pwm_trim - config_.pwm_min) - deadband);
  const double pwm = static_cast<double>(config_.pwm_trim) - deadband + clamped * span;
  return static_cast<uint16_t>(std::lround(
    std::clamp(pwm, static_cast<double>(config_.pwm_min), static_cast<double>(config_.pwm_trim))));
}

DifferentialThrustOutput CommandMux::mixDifferentialThrust(const TwistCommand & cmd) const
{
  DifferentialThrustOutput out;
  if (!cmd.isFinite()) {
    out.left_pwm = config_.pwm_trim;
    out.right_pwm = config_.pwm_trim;
    return out;
  }

  const double throttle = std::clamp(cmd.linear_x / std::max(0.01, config_.max_linear_speed), -1.0, 1.0);
  const double yaw = std::clamp(cmd.angular_z / std::max(0.01, config_.max_yaw_rate), -1.0, 1.0);

  // REP-103: yaw > 0 = turn LEFT => right T200 faster, left T200 slower/reverse.
  double left = throttle - yaw;
  double right = throttle + yaw;
  const double max_mag = std::max({1.0, std::abs(left), std::abs(right)});
  left /= max_mag;
  right /= max_mag;

  out.left_norm = left;
  out.right_norm = right;
  out.left_pwm = normToPwmWithDeadband(left);
  out.right_pwm = normToPwmWithDeadband(right);
  return out;
}

}  // namespace asv_fsm
