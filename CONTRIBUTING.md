# Contributing

Thanks for your interest in this project.

## What this repository is

An independent ROS 2 digital twin of the FarmBot Genesis, built on top of the manufacturer's
public CAD. It's an active, ongoing project (not an archived snapshot), so contributions that
move it forward are genuinely welcome — see the honest state of things in the README's
"Verified working" / "Roadmap" split and `docs/DESIGN.md` §14 (Known limitations) before picking
something to work on.

## Where to start

The most useful places to contribute right now, roughly in order of impact:

1. **The `z_axis_joint` oscillation** (README "Known issue", `docs/DESIGN.md` §14 item 11) — an
   unresolved undamped oscillation under live-physics teleop control. Root cause not isolated.
2. **MoveIt 2 trajectory-mode execution against live physics** (`docs/DESIGN.md` §14 item 12) —
   three concrete, documented issues, none fixed yet.
3. Anything under [Roadmap](README.md#roadmap--not-yet-independently-verified) — these exist in
   the codebase but haven't been re-confirmed working on a live run recently.

## Ground rules

- **Measure, don't guess.** This project's docs are written to distinguish "I checked this on a
  live run" from "this should work." If you fix something, please note how you verified it (a
  command, a measured value, a log line) rather than just asserting it works.
- **Keep the honesty split intact.** If you fix an item under Roadmap, move it up to "Verified
  working" — don't just delete the caveat.
- Match the surrounding code style; there's no separate style guide beyond what's already there.

## Development setup

```bash
sudo apt install ros-jazzy-urdf ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 ros-jazzy-tf2-ros \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-moveit ros-jazzy-cv-bridge python3-opencv python3-matplotlib

source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose
```

76 tests should pass on a clean build. CI (`.github/workflows/ci.yml`) runs the same build/test/
lint sequence on every push.

## Pull requests

1. Fork and branch from `main`
2. Keep the change focused — one concern per PR
3. Run `colcon test` locally before opening the PR
4. If you're changing the CAD→URDF pipeline (`generate_urdf.py`), make sure the classifier and
   home-anchor tests still pass — they pin down real, previously-fixed bugs

## Licensing

This project is licensed under the **Apache License 2.0**. By contributing, you agree that your
contributions will be licensed under the same terms. Note the physical robot CAD/design itself
is © FarmBot Inc., not this project — see the README's Credits section.

## Code of Conduct

Participation is governed by the [Code of Conduct](CODE_OF_CONDUCT.md).
