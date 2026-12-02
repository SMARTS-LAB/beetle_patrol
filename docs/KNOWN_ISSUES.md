# Known issues and what is not verified yet

Honest status as of **2026-11-09** (last hardware session 2026-10-28). New problems go to
[GitHub Issues](https://github.com/SMARTS-LAB/beetle_patrol/issues). This file lists what was already known
when the project moved here.

## Verified

| What | Where | When |
|---|---|---|
| Laptop (Humble) ↔ robot (Jazzy) comms: scan, IMU, camera, odom, tf, arm/disarm services | real robot | 2026-10-28 |
| Arm / disarm on a private domain (154) | real robot | 2026-10-28 |
| Wheels-lifted drive: all four wheels turn the right way, forward/reverse/rotate | real robot | 2026-10-28 |
| Watchdog disarms 2.03 s after the laptop heartbeat stops | real robot | 2026-10-28 |
| Patrol node + GUI running against the robot; a zone turns green when the robot enters it | real robot | 2026-10-28 |
| Robot-side stack up: slam_toolbox, Nav2 ("Managed nodes are active"), explore_lite, camera throttle 56 → 4.5 Hz | real robot | 2026-10-28 |
| Full patrol: 32 zone decisions, 15 motion warnings, 0 failed goals in ~8 min | Gazebo warehouse | 2026-11-09 |
| 244 unit tests | laptop / CI | every push |

## Not verified on hardware

- [ ] **A Nav2 goal actually reaching its target on the real robot.** Both lifted-robot goals were aborted by the
  planner ("Failed to create plan") on a nearly empty map. Retest on the floor in the 3 × 3 m area.
- [ ] **Goal completion from the status topic.** The Humble laptop cannot decode Jazzy's Nav2 result message, so the
  node reads `/navigate_to_pose/_action/status` with a 90 s timeout. This works in simulation but is unproven on the robot.
- [ ] **Autonomous mapping with `explore_lite`.** It is built and starts, but has never explored. Its parameter names
  (`min_frontier_size`, `costmap_updates_topic`, `orientation_scale`, `return_to_init`) were written from memory;
  check with `ros2 param list /explore`.
- [ ] **A full patrol on the real floor.**
- [ ] **Motion warnings on hardware.** The scan → map tf lookup fails at the scan's timestamp, so scans are skipped.
  (In Gazebo this was fixed by re-stamping scans 50 ms back, see `sim_gazebo/scan_restamp.py`.)
- [ ] **Wheel-level E-STOP.** The supplier's `cmd_vel_gate` has `auto_arm_for_nav: true` and forwards `/cmd_vel_nav`
  even while disarmed. Stopping relies on the bridge/STM32 refusing commands while disarmed, and that has not
  been measured at the wheels yet.
- [ ] **Odometry scale.** Odom reported 0.155 m for 0.30 m commanded (wheels lifted) and 0.027 m for ~0.10 m in an
  earlier test. Measure on the floor with a tape.
- [ ] `robot/start_base.sh` and `robot/start_patrol.sh` were rebuilt in this repo from the commands run by hand in
  the lab. The commands are the same, but these files themselves have not been run yet.

## Not built yet

- [ ] **Virtual boundary (geofence)** around the 3 × 3 m test area.
- [ ] **Grid origin from the real map.** `zones.yaml` assumes the robot starts in the middle of the room
  (origin −1.5, −1.5). Fix it after the first map with `tools/zone_overlay.py`.
- [ ] Dynamic zones that grow from `/map` (`patrol/discovery.py`). The logic is there but switched off
  (`dynamic.enabled: false`), and the GUI part is unfinished.
- [ ] Later ideas: ORB-SLAM hook, line-of-sight visit check.

## Supplier-side problems (not ours, left untouched)

- `/etc/systemd/system/lyra_base.service` on the robot has a mangled `ExecStart` and restarts every ~2 s
  (~600 restarts seen). We start the stack with `robot/start_base.sh` instead. The doctor warns about it.
- Supplier Nav2 values: `robot_radius` 0.15 m (the real half-diagonal is ≈ 0.26 m) and cruise speed 0.4 m/s. Our
  `robot/nav2_patrol_params.yaml` uses a 0.375 × 0.36 m footprint and 0.15 m/s; every change is commented.
- The robot logs EKF "failed to meet update rate" and wheel-odom "Encoder spike" warnings while standing still,
  and odom shows v = −0.02 m/s at rest.
- The robot rebooted by itself once on 2026-10-28 (clean `systemd-reboot`, power OK, cause unknown).
- `vendor/BeetleBot/`: the STM32 firmware and `sllidar_ros2` folders are empty upstream (see its `SOURCE.md`).
