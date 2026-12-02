# How this project was built

The commit history in this repo is the **real history**. The project was developed inside a larger course
workspace (`ROS_LAB/beetle_patrol/`) and moved here with `git filter-repo`, which kept only this project's
files and kept every commit's original date, message and author. `git log --stat` shows each step.

Author: **kl mithunvel**. Built with AI pair-programming (Anthropic's Claude), which is why commits carry
`Co-Authored-By` lines. The hardware tests, decisions and lab work were done on the real robot.

## Timeline

| Date | Stage | What happened | Commit |
|---|---|---|---|
| 2026-10-28 | **Robot bring-up** | New SSH key; fixed OpenCV (pip NumPy 2 clash); built `explore_lite` in a separate `~/patrol_ws` so the supplier's `~/lyra_ws` stays untouched | (robot, no code) |
| 2026-10-28 | **Pure logic first** | Zone heatmap, weighted priority, LiDAR + camera motion detection and fusion, YAML config with strict validation. 35 tests before any ROS code | `00d0729` |
| 2026-10-28 | **Engine + ROS node** | Mode/goal state machine with no ROS imports (testable), JSON message protocol, `patrol_node.py`, rosbag recorder. A test caught a high-risk zone being re-picked at once, so `min_revisit_s` was added | `00d0729` |
| 2026-10-28 | **Debugging the lab network** | `/lyra/armed` flapped and every node appeared twice. Cause: a second BeetleBot on the same ROS domain (155). Moved to a private domain (154) | `00d0729` |
| 2026-10-28 | **Safe hardware ladder** | 1) comms only → 2) arm/disarm, no motion → 3) 0.1 m/s for 1 s → 4) wheels lifted: all directions, watchdog cut-off measured at 2.03 s. Each rung was checked before going up | `00d0729` |
| 2026-10-28 | **Found Humble ↔ Jazzy gap** | Nav2 results never decode on the Humble laptop, so completion was switched to the action status topic with a timeout | `00d0729` |
| 2026-10-28 | **Simulator + GUI + robot stack** | Fake robot on an isolated domain (77) that refuses real-robot domains; Tkinter control panel with E-STOP; robot launch file, camera throttle, watchdog. 244 tests | `00d0729` |
| 2026-10-28 | **Scope cut** | Reduced to a fixed 3 × 3 m test area; dynamic zones switched off, not deleted | `00d0729` |
| 2026-11-09 | **Gazebo warehouse** | 12 × 9 m world, BeetleBot model, Nav2 + AMCL, walking intruder. Unchanged node + GUI: 32 decisions, 15 warnings, 0 failed goals. Captures in `media/gazebo/` | `db843f0` |
| 2026-12-02 | **Published** | Moved to this repo; supplier code vendored; setup guide, installer, doctor, CI and issue templates added | the commits after the merge |

## Engineering choices worth asking about

- **Logic without ROS.** Everything that decides (`patrol/`) is plain Python and unit-tested. The ROS node
  (`patrol_node.py`) is a thin adapter around it. That is why 244 tests run in CI without ROS installed.
- **Sim before hardware, hardware in small steps.** The simulator, then Gazebo, then the real robot one rung at a time,
  each with a stop condition. The robot never got a motion command before arm/disarm was proven.
- **Safety in layers.** GUI E-STOP (latched) → node E-STOP → robot-side watchdog that disarms if the laptop goes
  silent for 2 s → supplier arm gate / STM32. The sims refuse real-robot domains.
- **Don't touch the supplier stack.** Our robot files live in `~/patrol_ws`; supplier problems we found are
  documented, not patched ([`KNOWN_ISSUES.md`](KNOWN_ISSUES.md)).
- **Camera never warns alone.** Fused score = 0.7·LiDAR + 0.3·camera with a warn threshold above 0.3, and the
  camera is ignored while the robot moves (the whole image shifts).

## Reading the history

```bash
git log --reverse --stat                    # every step, oldest first
git show 00d0729 --stat                     # the main build (one big commit: the project was committed
                                            #  once it worked end to end, not file by file)
git log --follow -p -- patrol/priority.py   # how one file evolved
```
