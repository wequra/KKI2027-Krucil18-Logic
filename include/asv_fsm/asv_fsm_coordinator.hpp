#ifndef ASV_FSM__ASV_FSM_COORDINATOR_HPP_
#define ASV_FSM__ASV_FSM_COORDINATOR_HPP_

#include "asv_fsm/buoy_gate_fsm.hpp"
#include "asv_fsm/command_mux.hpp"
#include "asv_fsm/mission_fsm.hpp"
#include "asv_fsm/sub_mission_fsm.hpp"
#include "asv_fsm/types.hpp"

namespace asv_fsm
{

/// Snapshot emitted every coordinator tick (for ROS 2 publishing, telemetry, and testing).
struct CoordinatorOutput
{
  MissionState mission_state{MissionState::IDLE};
  BuoyState buoy_state{BuoyState::STANDBY};
  SubMissionState underwater_state{SubMissionState::INACTIVE};
  SubMissionState surface_state{SubMissionState::INACTIVE};
  SubMissionState docking_state{SubMissionState::INACTIVE};

  uint32_t run_id{0};
  uint32_t gate_count{0};
  uint32_t penalty_count{0};
  FaultReason last_fault{FaultReason::NONE};
  LedStatus led_status{LedStatus::WHITE_IDLE};

  bool capture_underwater_image{false};
  bool capture_surface_image{false};
  bool capture_is_fallback{false};

  TwistCommand cmd_vel{TwistCommand::stop()};
  DifferentialThrustOutput thrust{};
};

/// Top-level coordinator wiring Level-1 MissionFsm, Level-2A BuoyGateFsm,
/// Level-2B SubMissionFsm (x3), and CommandMux + Differential T200 Mixer.
class AsvFsmCoordinator
{
public:
  explicit AsvFsmCoordinator(const FsmConfig & config = FsmConfig{});

  // Operator controls
  MissionTransitionResult startMission(double now_sec);
  MissionTransitionResult abortMission();
  MissionTransitionResult pauseMission();
  MissionTransitionResult resumeMission();
  MissionTransitionResult resetToIdle();
  MissionTransitionResult recordPenalty(PenaltyReason reason, double now_sec);

  // Sensor inputs (mapped to ASV 2027 wiring)
  void onHeading(double heading_deg, double now_sec);
  void onGateObservation(const GateObservation & obs, double now_sec);
  void onUnderwaterTarget(const TargetObservation & obs);
  void onSurfaceTarget(const TargetObservation & obs);
  void onDockingTarget(const TargetObservation & obs);

  /// Main deterministic tick (recommended 20 Hz, dt = 0.05s).
  CoordinatorOutput step(double dt_sec, double now_sec, const HardwareStatus & hw);

  const MissionFsm & mission() const { return mission_; }
  const BuoyGateFsm & buoy() const { return buoy_; }
  const SubMissionFsm & underwater() const { return underwater_; }
  const SubMissionFsm & surface() const { return surface_; }
  const SubMissionFsm & docking() const { return docking_; }
  const CommandMux & mux() const { return mux_; }

private:
  MissionFsm mission_;
  BuoyGateFsm buoy_;
  SubMissionFsm underwater_;
  SubMissionFsm surface_;
  SubMissionFsm docking_;
  CommandMux mux_;
};

}  // namespace asv_fsm

#endif  // ASV_FSM__ASV_FSM_COORDINATOR_HPP_
