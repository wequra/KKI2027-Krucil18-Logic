#ifndef ASV_FSM__COMMAND_MUX_HPP_
#define ASV_FSM__COMMAND_MUX_HPP_

#include <array>
#include <cstdint>

#include "asv_fsm/types.hpp"

namespace asv_fsm
{

/// Exclusive command ownership slots (no controller may bypass the mux).
enum class CommandSource : size_t
{
  BUOY = 0,
  UNDERWATER = 1,
  SURFACE = 2,
  DOCKING = 3,
  COUNT = 4
};

/// State-gated Command Mux + Differential T200 Thrust Mixer + Deadman Safety.
class CommandMux
{
public:
  explicit CommandMux(const FsmConfig & config = FsmConfig{});

  /// Update active mission state (publishes neutral Twist(0,0) on every handoff).
  void updateMissionState(MissionState state, double now_sec);

  /// Submit a velocity command from a specific Level-2 controller.
  void submitCommand(CommandSource source, const TwistCommand & cmd, double now_sec);

  /// Evaluate active output command (enforcing mission heartbeat, cmd timeout, and E-stop).
  TwistCommand selectCommand(double now_sec, bool estop_active = false);

  /// Convert REP-103 TwistCommand into 2x BlueRobotics T200 + Basic 30A ESC PWM
  /// (I/O PWM 1 = Left thruster, I/O PWM 2 = Right thruster) with deadband compensation.
  DifferentialThrustOutput mixDifferentialThrust(const TwistCommand & cmd) const;

  MissionState activeState() const { return mission_state_; }

private:
  uint16_t normToPwmWithDeadband(double norm) const;

  struct TimedCommand
  {
    bool valid{false};
    TwistCommand cmd{};
    double timestamp_sec{0.0};
  };

  FsmConfig config_;
  MissionState mission_state_{MissionState::IDLE};
  double last_mission_state_sec_{-1.0};
  bool handoff_neutral_pending_{false};
  std::array<TimedCommand, static_cast<size_t>(CommandSource::COUNT)> slots_{};
};

}  // namespace asv_fsm

#endif  // ASV_FSM__COMMAND_MUX_HPP_
