#include "asv_fsm/asv_fsm_coordinator.hpp"

namespace asv_fsm
{

AsvFsmCoordinator::AsvFsmCoordinator(const FsmConfig & config)
: mission_(config),
  buoy_(config),
  underwater_(SubMissionMode::UNDERWATER, config),
  surface_(SubMissionMode::SURFACE, config),
  docking_(SubMissionMode::DOCKING, config),
  mux_(config)
{
}

MissionTransitionResult AsvFsmCoordinator::startMission(double now_sec)
{
  return mission_.startMission(now_sec);
}

MissionTransitionResult AsvFsmCoordinator::abortMission()
{
  return mission_.abortMission();
}

MissionTransitionResult AsvFsmCoordinator::pauseMission()
{
  return mission_.pauseMission();
}

MissionTransitionResult AsvFsmCoordinator::resumeMission()
{
  return mission_.resumeMission();
}

MissionTransitionResult AsvFsmCoordinator::resetToIdle()
{
  return mission_.resetToIdle();
}

MissionTransitionResult AsvFsmCoordinator::recordPenalty(PenaltyReason reason, double now_sec)
{
  return mission_.recordPenalty(reason, now_sec);
}

void AsvFsmCoordinator::onHeading(double heading_deg, double now_sec)
{
  buoy_.onHeading(heading_deg, now_sec);
}

void AsvFsmCoordinator::onGateObservation(const GateObservation & obs, double now_sec)
{
  buoy_.onGateObservation(obs, now_sec);
}

void AsvFsmCoordinator::onUnderwaterTarget(const TargetObservation & obs)
{
  underwater_.onTargetObservation(obs);
}

void AsvFsmCoordinator::onSurfaceTarget(const TargetObservation & obs)
{
  surface_.onTargetObservation(obs);
}

void AsvFsmCoordinator::onDockingTarget(const TargetObservation & obs)
{
  docking_.onTargetObservation(obs);
}

CoordinatorOutput AsvFsmCoordinator::step(double dt_sec, double now_sec, const HardwareStatus & hw)
{
  // 1. Level-1 periodic checks (PRECHECK, hardware failsafe, run timeout).
  mission_.update(now_sec, hw);

  // 2. Sync state & run_id down to all Level-2 FSMs and CommandMux.
  const MissionState m_state = mission_.state();
  const uint32_t run_id = mission_.runId();
  buoy_.syncMission(m_state, run_id);
  underwater_.syncMission(m_state, run_id, now_sec);
  surface_.syncMission(m_state, run_id, now_sec);
  docking_.syncMission(m_state, run_id, now_sec);
  mux_.updateMissionState(m_state, now_sec);

  // 3. Step Level-2 FSMs & feed commands into CommandMux.
  const TwistCommand buoy_cmd = buoy_.update(dt_sec, now_sec);
  const SubMissionOutput uw_out = underwater_.update(now_sec);
  const SubMissionOutput surf_out = surface_.update(now_sec);
  const SubMissionOutput dock_out = docking_.update(now_sec);

  mux_.submitCommand(CommandSource::BUOY, buoy_cmd, now_sec);
  mux_.submitCommand(CommandSource::UNDERWATER, uw_out.cmd, now_sec);
  mux_.submitCommand(CommandSource::SURFACE, surf_out.cmd, now_sec);
  mux_.submitCommand(CommandSource::DOCKING, dock_out.cmd, now_sec);

  // 4. Escalate Level-2 completion & maneuver faults back to Level-1.
  if (buoy_.hasManeuverFault() && mission_.state() == MissionState::NAVIGATING_BUOYS) {
    mission_.triggerFailsafe(FaultReason::MANEUVER_TIMEOUT, now_sec);
  } else {
    mission_.onBuoyGateCount(buoy_.gateCount(), buoy_.activeRunId());
  }

  if (uw_out.phase_done) {
    mission_.markUnderwaterCaptured(uw_out.run_id);
  }
  if (surf_out.phase_done) {
    mission_.markSurfaceCaptured(surf_out.run_id);
  }
  if (dock_out.phase_done) {
    mission_.markDockingCompleted(dock_out.run_id);
  }

  // Re-sync Level-2 FSMs & Mux immediately if Level-1 just transitioned,
  // so neutral handoff triggers and new-phase observations are not wiped on the next tick.
  if (mission_.state() != m_state || mission_.runId() != run_id) {
    const MissionState next_state = mission_.state();
    const uint32_t next_run = mission_.runId();
    buoy_.syncMission(next_state, next_run);
    underwater_.syncMission(next_state, next_run, now_sec);
    surface_.syncMission(next_state, next_run, now_sec);
    docking_.syncMission(next_state, next_run, now_sec);
    mux_.updateMissionState(next_state, now_sec);
  }

  // 5. Select final safe TwistCommand and compute 2x T200 differential PWM.
  CoordinatorOutput out;
  out.mission_state = mission_.state();
  out.buoy_state = buoy_.state();
  out.underwater_state = underwater_.state();
  out.surface_state = surface_.state();
  out.docking_state = docking_.state();
  out.run_id = mission_.runId();
  out.gate_count = mission_.buoyPairsPassed();
  out.penalty_count = mission_.penaltyCount();
  out.last_fault = mission_.lastFault();
  out.led_status = mission_.recommendedLed();
  out.capture_underwater_image = uw_out.request_capture_image;
  out.capture_surface_image = surf_out.request_capture_image;
  out.capture_is_fallback = uw_out.capture_is_fallback || surf_out.capture_is_fallback;

  out.cmd_vel = mux_.selectCommand(now_sec, hw.estop_active);
  out.thrust = mux_.mixDifferentialThrust(out.cmd_vel);
  return out;
}

}  // namespace asv_fsm
