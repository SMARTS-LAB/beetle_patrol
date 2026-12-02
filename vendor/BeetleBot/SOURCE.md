# Source of `vendor/BeetleBot/`

This folder is the **robot supplier's own code**, copied unchanged so the patrol project can be read next to
the stack it runs on. Nothing in this folder was written or edited by us (except this `SOURCE.md`).

| | |
|---|---|
| Supplier | VEEROBOT / Siliris Technologies, Bengaluru — <https://veerobot.com> |
| Upstream repo | <https://github.com/VEEROBOT/BeetleBot> |
| Commit copied | `9427abf56752b45bc1a1edcf23be0270699c7aa9` (`v1.0-6-g9427abf`, 2026-05-29, "Update README.md") |
| How it was copied | `git -C BeetleBot archive 9427abf \| tar -x -C vendor/BeetleBot` — byte-for-byte the upstream tree |
| Copied on | 2026-12-02 |

## License

The upstream repo has **no top-level `LICENSE` file**, but its README states **GPLv3**, and every ROS package
declares its license in `package.xml`:

| Package (`lyra_ws/src/…`) | License |
|---|---|
| `beetlebot_description`, `lyra_bridge`, `lyra_bringup`, `lyra_cmd_vel_gate`, `lyra_config`, `lyra_control`, `lyra_localization`, `lyra_nav2`, `lyra_slam`, `lyra_visualization` | GPLv3 |
| `camera_ros` | MIT |

## Two folders the supplier does not publish

Upstream, `STM32F405RGTx/` (the STM32 "Lyra" motor-controller firmware) and `lyra_ws/src/sllidar_ros2/` (the
RPLiDAR driver) are **git submodule pointers with no `.gitmodules` file**, so they have no contents on GitHub
and `git archive` cannot copy them. They are therefore absent here too:

| Folder | Upstream pointer | Where to get it |
|---|---|---|
| `STM32F405RGTx/` | `31e67a6` | Not published. The firmware comes pre-flashed on the robot. |
| `lyra_ws/src/sllidar_ros2/` | `3430009` | Slamtec's public driver: <https://github.com/Slamtec/sllidar_ros2> (already built on the robot) |

GPLv3 text: <https://www.gnu.org/licenses/gpl-3.0.txt>. The repository's top-level `LICENSE` (MIT) covers
**only our own code** outside `vendor/`; it does not relicense anything in this folder.

## How the patrol project uses it

The patrol code does **not** import or link this code. It talks to the running supplier stack over ROS 2 topics
and services (`/scan`, `/odometry/filtered`, `/imu/data`, `/cmd_vel_nav`, `/lyra/arm`, `/lyra/disarm`, …), and
`robot/patrol_robot.launch.py` loads the supplier's `lyra_slam` config from the robot's installed
`~/lyra_ws`. This copy is for reference; the robot ships with this stack already built.

## Refreshing

Re-copy from a newer upstream commit with the same `git archive` command, update the table above, and commit
it as its own commit ("Update vendored BeetleBot to <sha>").
