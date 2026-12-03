#ifndef ASV_FSM__SUB_MISSION_FSM_HPP_
#define ASV_FSM__SUB_MISSION_FSM_HPP_

#include <cstdint>

#include "asv_fsm/types.hpp"

namespace asv_fsm
{

/// Output of one SubMissionFsm step.
struct SubMissionOutput
{
  TwistCommand cmd{TwistCommand::stop()};
  bool request_capture_image{false};
  bool capture_is_fallback{false};
  bool phase_done{false};
  uint32_t run_id{0};
};

/// Level-2B Sub-Mission Controller FSM for UNDERWATER (Logitech C270),
/// SURFACE (OAK-D Lite), and DOCKING (OAK-D Lite stereo depth + width ratio).
/// Fixes KKI 2026 baseline gaps:
/// - Explicit docking search sweep & timeout (no infinite stop)
/// - Syncs reset with run_id
/// - Keeps asserting phase_done until Level-1 acknowledges transition (no fire-and-forget drop)
class SubMissionFsm
{
public:
  SubMissionFsm(SubMissionMode mode, const FsmConfig & config = FsmConfig{});

  void syncMission(MissionState mission_state, uint32_t run_id, double now_sec);
  void onTargetObservation(const TargetObservation & obs);
  SubMissionOutput update(double now_sec);
  void reset();

  SubMissionMode mode() const { return mode_; }
  SubMissionState state() const { return state_; }
  MissionState requiredMissionState() const;

private:
  double searchTimeoutSec() const;
  SubMissionOutput stepUnderwater(double now_sec, double elapsed_sec);
  SubMissionOutput stepSurface(double now_sec, double elapsed_sec);
  SubMissionOutput stepDocking(double now_sec, double elapsed_sec);

  SubMissionMode mode_;
  FsmConfig config_;
  SubMissionState state_{SubMissionState::INACTIVE};
  MissionState mission_state_{MissionState::IDLE};
  uint32_t active_run_id_{0};

  TargetObservation latest_obs_{};
  int consistent_hits_{0};
  bool near_seen_{false};
  bool capture_emitted_{false};
  double active_started_sec_{0.0};
  double stabilize_started_sec_{-1.0};
};

}  // namespace asv_fsm

#endif  // ASV_FSM__SUB_MISSION_FSM_HPP_
