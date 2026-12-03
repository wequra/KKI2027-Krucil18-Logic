#include <cassert>
#include <cmath>
#include <iostream>
#include <limits>
#include <string>

#include "asv_fsm/asv_fsm_coordinator.hpp"

using namespace asv_fsm;

namespace
{

HardwareStatus healthyHardware()
{
  HardwareStatus hw;
  hw.fcu_connected = true;
  hw.fcu_armed = true;
  hw.estop_active = false;
  hw.rc_link_ok = true;
  hw.oakd_camera_ok = true;
  hw.underwater_cam_ok = true;
  hw.compass_ok = true;
  hw.rtk_fixed = true;
  hw.battery_voltage_v = 15.8;  // Healthy 4S LiPo
  hw.drybox_temp_c = 38.0;      // Healthy DS18B20
  return hw;
}

GateObservation makeGate(
  int64_t red_id, int64_t green_id, double err_x, double depth_m,
  double radius_px = 30.0, bool visible = true, const std::string & session = "sess-1")
{
  GateObservation g;
  g.valid = visible;
  g.tracker_session = session;
  g.red_id = red_id;
  g.green_id = green_id;
  g.red_visible = visible;
  g.green_visible = visible;
  g.horizontal_error = err_x;
  g.red_radius_px = radius_px;
  g.green_radius_px = radius_px;
  g.gate_depth_m = depth_m;
  return g;
}

void passOneGate(
  AsvFsmCoordinator & coord, double & t, const HardwareStatus & hw,
  int64_t red_id, int64_t green_id)
{
  // 3-frame confirmation -> APPROACHING
  for (int i = 0; i < 3; ++i) {
    t += 0.05;
    coord.onHeading(0.0, t);
    coord.onGateObservation(makeGate(red_id, green_id, 0.05, 4.5), t);
    coord.step(0.05, t, hw);
  }
  assert(coord.buoy().state() == BuoyState::APPROACHING);

  // Near gate via OAK-D Lite stereo depth (<= 2.2m) -> PASSING
  t += 0.05;
  coord.onHeading(0.0, t);
  coord.onGateObservation(makeGate(red_id, green_id, 0.0, 1.8), t);
  coord.step(0.05, t, hw);
  assert(coord.buoy().state() == BuoyState::PASSING);

  // Pass through (lost >= 8 frames AND >= min_passing_duration_s = 0.6s -> 14 ticks = 0.7s)
  for (int i = 0; i < 14; ++i) {
    t += 0.05;
    coord.onHeading(0.0, t);
    coord.onGateObservation(makeGate(red_id, green_id, 0.0, -1.0, 0.0, false), t);
    coord.step(0.05, t, hw);
  }
}

void testIdleStandbyGating()
{
  AsvFsmCoordinator coord;
  const auto hw = healthyHardware();
  double t = 1.0;

  // Even if buoys are seen while Mission is IDLE, BuoyGateFsm MUST stay in STANDBY!
  for (int i = 0; i < 5; ++i) {
    t += 0.05;
    coord.onGateObservation(makeGate(1, 2, 0.0, 1.5), t);
    const auto out = coord.step(0.05, t, hw);
    assert(out.mission_state == MissionState::IDLE);
    assert(out.buoy_state == BuoyState::STANDBY);
    assert(out.gate_count == 0);
    assert(out.cmd_vel.linear_x == 0.0 && out.cmd_vel.angular_z == 0.0);
    assert(out.thrust.left_pwm == 1500 && out.thrust.right_pwm == 1500);
  }
  std::cout << "[PASS] testIdleStandbyGating\n";
}

void testPrecheckAndHardwareFailsafe()
{
  AsvFsmCoordinator coord;
  double t = 10.0;
  auto hw = healthyHardware();
  hw.oakd_camera_ok = false;

  assert(coord.startMission(t).success);
  auto out = coord.step(0.05, t, hw);
  assert(out.mission_state == MissionState::PRECHECK);
  assert(out.last_fault == FaultReason::OAKD_CAMERA_LOST);

  // Once OAK-D Lite comes online, PRECHECK passes -> NAVIGATING_BUOYS
  hw.oakd_camera_ok = true;
  t += 0.05;
  out = coord.step(0.05, t, hw);
  assert(out.mission_state == MissionState::NAVIGATING_BUOYS);
  assert(out.led_status == LedStatus::GREEN_AUTONOMOUS);

  // Simulate 4S LiPo undervoltage (< 13.6V) via PM06 V2 -> FAILSAFE
  hw.battery_voltage_v = 13.2;
  t += 0.05;
  out = coord.step(0.05, t, hw);
  assert(out.mission_state == MissionState::FAILSAFE);
  assert(out.last_fault == FaultReason::LOW_BATTERY);
  assert(out.led_status == LedStatus::RED_FAULT_STOP);
  assert(out.cmd_vel.linear_x == 0.0 && out.cmd_vel.angular_z == 0.0);

  // Simulate drybox overtemp (DS18B20 > 65C)
  hw = healthyHardware();
  coord.startMission(t += 1.0);
  coord.step(0.05, t += 0.05, hw);
  assert(coord.mission().state() == MissionState::NAVIGATING_BUOYS);
  hw.drybox_temp_c = 68.5;
  out = coord.step(0.05, t += 0.05, hw);
  assert(out.mission_state == MissionState::FAILSAFE);
  assert(out.last_fault == FaultReason::DRYBOX_OVERTEMP);

  // Simulate E-Stop XA2 / FlySky SwA
  hw = healthyHardware();
  coord.startMission(t += 1.0);
  coord.step(0.05, t += 0.05, hw);
  hw.estop_active = true;
  out = coord.step(0.05, t += 0.05, hw);
  assert(out.mission_state == MissionState::FAILSAFE);
  assert(out.last_fault == FaultReason::ESTOP_TRIGGERED);

  std::cout << "[PASS] testPrecheckAndHardwareFailsafe\n";
}

void testPauseResumeAndPenaltyRunIdReset()
{
  FsmConfig cfg;
  cfg.pause_on_penalty_reset = true;
  AsvFsmCoordinator coord(cfg);
  const auto hw = healthyHardware();
  double t = 1.0;

  coord.startMission(t);
  coord.step(0.05, t += 0.05, hw);
  assert(coord.mission().state() == MissionState::NAVIGATING_BUOYS);
  const uint32_t run1 = coord.mission().runId();

  // Pass Gate 1
  passOneGate(coord, t, hw, 10, 11);
  assert(coord.mission().buoyPairsPassed() == 1);
  assert(coord.buoy().gateCount() == 1);

  // Pause preserves gate_count and puts buoy in STANDBY
  assert(coord.pauseMission().success);
  auto out = coord.step(0.05, t += 0.05, hw);
  assert(out.mission_state == MissionState::PAUSED);
  assert(out.buoy_state == BuoyState::STANDBY);
  assert(out.gate_count == 1);
  assert(out.cmd_vel.linear_x == 0.0);

  // Resume restores NAVIGATING_BUOYS with gate_count still 1
  assert(coord.resumeMission().success);
  out = coord.step(0.05, t += 0.05, hw);
  assert(out.mission_state == MissionState::NAVIGATING_BUOYS);
  assert(out.gate_count == 1);

  // Record 5 penalties: still active, -25 score delta
  for (int i = 0; i < 5; ++i) {
    assert(coord.recordPenalty(PenaltyReason::BUOY_TOUCH, t += 0.1).success);
    assert(coord.mission().state() == MissionState::NAVIGATING_BUOYS);
  }
  assert(coord.mission().penaltyCount() == 5);
  assert(coord.mission().penaltyScoreDelta() == -25);

  // 6th penalty (> 5) resets mission AND increments run_id, resetting BuoyGateFsm too!
  assert(coord.recordPenalty(PenaltyReason::BOUNDARY_VIOLATION, t += 0.1).success);
  out = coord.step(0.05, t += 0.05, hw);
  assert(out.run_id == run1 + 1);
  assert(out.mission_state == MissionState::PAUSED);
  assert(out.gate_count == 0);
  assert(coord.buoy().gateCount() == 0);
  assert(coord.buoy().activeRunId() == run1 + 1);

  std::cout << "[PASS] testPauseResumeAndPenaltyRunIdReset\n";
}

void testGate3CorneringAndVisualPreemption()
{
  FsmConfig cfg;
  cfg.course_layout = CourseLayout::LAYOUT_A;
  cfg.gate_clear_time_s = 0.2;
  cfg.use_blind_arc_preemption = true;
  cfg.preemption_confirm_frames = 2;
  AsvFsmCoordinator coord(cfg);
  const auto hw = healthyHardware();
  double t = 1.0;

  coord.startMission(t);
  coord.step(0.05, t += 0.05, hw);

  // Pass gates 1, 2, 3
  passOneGate(coord, t, hw, 101, 102);
  passOneGate(coord, t, hw, 103, 104);
  passOneGate(coord, t, hw, 105, 106);

  assert(coord.buoy().gateCount() == 3);
  assert(coord.buoy().state() == BuoyState::CLEARING_GATE);

  // Clear for 0.2s -> enters BLIND_CORNERING_ARC turning LEFT (0 -> 270 deg)
  for (int i = 0; i < 5; ++i) {
    t += 0.05;
    coord.onHeading(0.0, t);
    coord.step(0.05, t, hw);
  }
  assert(coord.buoy().state() == BuoyState::BLIND_CORNERING_ARC);
  assert(std::abs(coord.buoy().turnTargetHeadingDeg() - 270.0) < 1e-6);

  // During blind arc, Gate 4 enters OAK-D Lite FOV for 2 frames -> Visual Preemption!
  for (int i = 0; i < 2; ++i) {
    t += 0.05;
    coord.onHeading(330.0, t);
    coord.onGateObservation(makeGate(107, 108, 0.1, 5.0), t);
    coord.step(0.05, t, hw);
  }
  assert(coord.buoy().state() == BuoyState::APPROACHING);

  std::cout << "[PASS] testGate3CorneringAndVisualPreemption\n";
}

void testFullEndToEndMissionAndT200Mixer()
{
  FsmConfig cfg;
  cfg.total_buoy_pairs = 2;  // Short 2-gate mission for end-to-end check
  cfg.sub_stabilize_s = 0.2;
  cfg.uw_consistent_frames = 2;
  AsvFsmCoordinator coord(cfg);
  const auto hw = healthyHardware();
  double t = 1.0;

  // 1. Start -> PRECHECK -> NAVIGATING_BUOYS
  coord.startMission(t);
  coord.step(0.05, t += 0.05, hw);
  assert(coord.mission().state() == MissionState::NAVIGATING_BUOYS);

  // 2. Pass 2 gates -> auto transition to UNDERWATER_IMAGING
  passOneGate(coord, t, hw, 1, 2);
  passOneGate(coord, t, hw, 3, 4);
  assert(coord.mission().state() == MissionState::UNDERWATER_IMAGING);

  // 3. Underwater imaging (Logitech C270 detects centered blue box)
  TargetObservation uw_obs{true, 0.02, 0.20, -1.0, true, t};
  bool uw_captured = false;
  for (int i = 0; i < 10 && coord.mission().state() == MissionState::UNDERWATER_IMAGING; ++i) {
    t += 0.05;
    coord.onUnderwaterTarget(uw_obs);
    const auto out = coord.step(0.05, t, hw);
    if (out.capture_underwater_image) {
      uw_captured = true;
    }
  }
  assert(uw_captured);
  assert(coord.mission().state() == MissionState::SURFACE_IMAGING);

  // 4. Surface imaging (OAK-D Lite detects green box width_ratio >= 0.25)
  TargetObservation surf_obs{true, -0.03, 0.28, 2.0, true, t};
  bool surf_captured = false;
  for (int i = 0; i < 10 && coord.mission().state() == MissionState::SURFACE_IMAGING; ++i) {
    t += 0.05;
    coord.onSurfaceTarget(surf_obs);
    const auto out = coord.step(0.05, t, hw);
    if (out.capture_surface_image) {
      surf_captured = true;
    }
  }
  assert(surf_captured);
  assert(coord.mission().state() == MissionState::DOCKING);

  // 5. Docking via OAK-D Lite stereo depth (<= 0.85m) -> COMPLETED
  TargetObservation dock_obs{true, 0.0, 0.30, 0.80, true, t};
  t += 0.05;
  coord.onDockingTarget(dock_obs);
  const auto done_out = coord.step(0.05, t, hw);
  assert(done_out.mission_state == MissionState::COMPLETED);
  assert(done_out.led_status == LedStatus::BLUE_COMPLETED);
  assert(done_out.cmd_vel.linear_x == 0.0 && done_out.cmd_vel.angular_z == 0.0);

  // 6. Verify T200 Differential Thrust Mixer + deadband + NaN guard
  CommandMux mux(cfg);
  const auto fwd = mux.mixDifferentialThrust(TwistCommand{0.8, 0.0});
  assert(fwd.left_pwm == 1800 && fwd.right_pwm == 1800);

  // Turn LEFT (angular_z > 0): right T200 forward (>1500), left T200 reverse (<1500)
  const auto left_pivot = mux.mixDifferentialThrust(TwistCommand{0.0, 1.0});
  assert(left_pivot.left_pwm == 1200 && left_pivot.right_pwm == 1800);

  const auto nan_safe = mux.mixDifferentialThrust(
    TwistCommand{std::numeric_limits<double>::quiet_NaN(), 0.0});
  assert(nan_safe.left_pwm == 1500 && nan_safe.right_pwm == 1500);

  std::cout << "[PASS] testFullEndToEndMissionAndT200Mixer\n";
}

void testDockingTimeoutProtection()
{
  FsmConfig cfg;
  cfg.total_buoy_pairs = 1;
  cfg.docking_search_timeout_s = 1.0;
  cfg.sub_stabilize_s = 0.1;
  cfg.uw_consistent_frames = 1;
  AsvFsmCoordinator coord(cfg);
  const auto hw = healthyHardware();
  double t = 1.0;

  coord.startMission(t);
  coord.step(0.05, t += 0.05, hw);
  passOneGate(coord, t, hw, 1, 2);
  // Skip quickly through UW and Surface
  for (int i = 0; i < 6; ++i) {
    t += 0.05;
    coord.onUnderwaterTarget(TargetObservation{true, 0.0, 0.2, -1.0, true, t});
    coord.step(0.05, t, hw);
  }
  for (int i = 0; i < 6; ++i) {
    t += 0.05;
    coord.onSurfaceTarget(TargetObservation{true, 0.0, 0.3, 2.0, true, t});
    coord.step(0.05, t, hw);
  }
  assert(coord.mission().state() == MissionState::DOCKING);

  // No docking target detected -> sweeps gently, then times out after 1.0s instead of freezing!
  for (int i = 0; i < 25; ++i) {
    t += 0.05;
    coord.onDockingTarget(TargetObservation{false, 0.0, 0.0, -1.0, true, t});
    coord.step(0.05, t, hw);
  }
  assert(coord.mission().state() == MissionState::COMPLETED);
  std::cout << "[PASS] testDockingTimeoutProtection\n";
}

}  // namespace

int main()
{
  testIdleStandbyGating();
  testPrecheckAndHardwareFailsafe();
  testPauseResumeAndPenaltyRunIdReset();
  testGate3CorneringAndVisualPreemption();
  testFullEndToEndMissionAndT200Mixer();
  testDockingTimeoutProtection();
  std::cout << "ALL ASV 2027 C++ FSM TESTS PASSED!\n";
  return 0;
}
