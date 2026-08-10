# Farmbot ROS2 Jazzy

A ROS 2 Jazzy digital twin of the [FarmBot Genesis](https://genesis.farm.bot) —
an open-source Cartesian precision-agriculture robot — built from the
manufacturer's real CAD geometry, with Gazebo physics and a camera-based
plant detector.

The manufacturer's software has no simulator and no ROS interface. This
workspace gives the machine both.

![FarmBot Genesis full CAD model in RViz](docs/images/rviz_full_model.png)
<p align="center"><em>Full CAD mesh detail rendered in RViz via <code>display.launch.py</code> — every part below is the manufacturer's real Onshape geometry, not a placeholder.</em></p>

I try to keep this README limited to what I've actually sat down and checked works on a live
run, rather than what I think should work from reading the code. Anything I haven't gotten
around to re-checking recently is listed honestly under
[Roadmap](#roadmap--not-yet-independently-verified) instead of being claimed as done.

---

## What I've checked works

I went through each of these against a live, running system — not just "the code looks right" —
most recently on 2026-08-10 against a fresh clone.

- **CAD → URDF pipeline.** The manufacturer's 1,174-part Onshape assembly gets automatically
  consolidated into a 5-link / 3-DOF kinematic model by a scripted, repeatable pipeline, keeping
  every original mesh for visual fidelity. 20 unit tests cover part classification and
  home-anchor math, and the output URDF passes `check_urdf`.
- **Full native build and test suite.** `colcon build` + `colcon test` — 76 tests passing
  (classifier, kinematics, world-anchor fix, and the standard `ament` lint set), and I re-ran
  this on a fresh clone, not just my dev tree.
- **RViz visualization, standalone.** `display.launch.py` — full CAD mesh detail,
  `joint_state_publisher_gui` sliders move the model correctly.
- **Gazebo physics simulation — X and Y axes.** `gz_sim.launch.py` (teleop mode): the robot
  spawns at `(0,0,0)` and actually stays there instead of free-falling (I checked this with
  repeated `gz model -p` pose queries); all 4 controllers come up active; `/joint_states`
  publishes at ~100 Hz; the camera publishes at 10–15 Hz; the plant detector reports 0% coverage
  against the empty world, which is what I'd expect. Commanding `x_axis_joint`/`y_axis_joint` to
  a target position against live physics settles to within 0.001 m and holds there.
- **Keyboard teleop, clamp logic.** `teleop_keyboard.py`'s joint-limit clamping matches the
  URDF's actual limits — I checked this by comparing the code against the config directly.

## Known issue (not fixed yet)

- **`z_axis_joint` won't settle under live-physics position control.** Commanding it to a target
  produces a sustained, undamped oscillation (roughly ±0.15 m around the target) that doesn't
  decay even after 50+ seconds of continuous commanding — I confirmed this live by sampling
  `/joint_states` directly. I tried lowering the control gain and separately raising the joint's
  effort limit, and neither fixed it. I haven't isolated the root cause yet. Full write-up in
  `docs/DESIGN.md` §14 item 11. Until I get to the bottom of this, treat direct Z-axis position
  control as non-functional — X and Y aren't affected.

---

## Roadmap / not yet re-verified

Everything here exists in the codebase — none of it's vaporware — but I haven't sat down and
re-confirmed it working end-to-end recently, so I'm not claiming it works above. A couple of
these I used to think worked and only found out otherwise on closer testing; see
`docs/DESIGN.md` and `test/CHECKLIST.md` for the specifics.

- **Docker build and run.** `Dockerfile`/`docker-compose.yml` exist and are documented, but I
  haven't re-run a fresh `docker build` / `docker compose up` in this pass.
- **MoveIt 2 motion planning, trajectory mode against live physics.** I tried this live on
  2026-08-10 and stopped partway through after running into three separate, concrete issues:
  RViz's `RobotModel` display errors out because two nodes publish conflicting
  `/robot_description` content; `moveit_planning_execution.launch.py`'s RViz has no default
  display config, so the planning panel isn't there without manual setup; and RViz's
  MotionPlanning panel defaults to the Pilz pipeline with no planner ID set, which fails
  immediately instead of falling back to OMPL. None of these are fixed yet, and I don't know
  whether the Z-axis oscillation above also shows up in trajectory-mode execution.
- **MoveIt 2 mock-hardware demo** (`demo.launch.py`, plan + execute with no physics).
- **Pilz industrial motion planner** (PTP/LIN/CIRC) execution.
- **Planner benchmarking and coverage-path scripts**
  (`benchmark_planners.py`, `coverage_path.py`).
- **CI pipeline** (`ci.yml`) — haven't re-confirmed it's green on a fresh push recently.
- **RViz `viewer_only` mode showing full mesh detail while attached to a live Gazebo session.**
  It currently falls back to simplified collision boxes; I tried a fix and reverted it after it
  caused a worse `/tf` conflict. See `docs/DESIGN.md` §14 item 10.

---

## Requirements

Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Sim 8 (Harmonic)

```bash
sudo apt install ros-jazzy-urdf ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher-gui ros-jazzy-rviz2 ros-jazzy-tf2-ros \
  ros-jazzy-ros2-control ros-jazzy-ros2-controllers \
  ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge ros-jazzy-gz-ros2-control \
  ros-jazzy-moveit ros-jazzy-cv-bridge python3-opencv python3-matplotlib
```

---

## Build

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Source both `setup.bash` files in every new terminal.

> **Note:** keep the workspace on a path with **no spaces**. `resource_retriever`
> hands mesh `file://` URIs straight to libcurl, which rejects unencoded spaces.

---

## Run (verified paths only)

### Visualize the model

```bash
ros2 launch farmbot_description display.launch.py
```

RViz with full CAD mesh detail and a slider per axis.

### Simulate physics (X/Y verified, Z has a known issue — see above)

```bash
ros2 launch farmbot_description gz_sim.launch.py
```

Headless by default (`gui:=true` opens a Gazebo window). To watch it move,
attach a viewer-only RViz in a second terminal — note this currently shows
simplified collision-box geometry, not full mesh detail (see Roadmap):

```bash
ros2 launch farmbot_description display.launch.py viewer_only:=true use_sim_time:=true
```

Sanity check:

```bash
ros2 control list_controllers      # 4 controllers, all "active"
ros2 topic hz /joint_states        # ~99 Hz
```

### Drive it from the keyboard

```bash
ros2 run farmbot_description teleop_keyboard.py
```

| Key | Action | Range |
|-----|--------|-------|
| `W` / `S` | X axis ± (along the tracks) | 0 – 2.7 m |
| `A` / `D` | Y axis ± (along the beam) | 0 – 1.3 m |
| `Q` / `E` | Z axis ± (tool head, **known issue, see above**) | −0.4 – 0 m |
| `R` | Home (0, 0, 0) | |
| `ESC` | Quit | |

Step size defaults to 0.05 m: `--ros-args -p step_size:=0.1`. Commands are
clamped to the joint limits.

---

## Test

```bash
colcon test && colcon test-result --verbose
```

76 tests: a 10-case unit suite for the CAD-part classifier, a 10-case suite
for the X/Y/Z home-anchor math, a 3-case suite for the Gazebo world-anchor
fix, plus the standard ament lint set across both packages.

---

## The robot

Three orthogonal prismatic axes. Z rides a leadscrew rather than a belt, so
its velocity limit is one fifth of X and Y — a real mechanical property,
reflected throughout the model.

```
base_link
├── supporting_infrastructure   (fixed)
└── x_axis_link                 (prismatic, X)
    └── y_axis_link             (prismatic, Y)
        └── z_axis_link         (prismatic, Z)
            ├── tool_link       (fixed) ← UTM tool mount, MoveIt tip frame
            └── camera_link     (fixed) ← downward camera
```

| Joint | Range | Max velocity |
|---|---|---|
| `x_axis_joint` | 0 → 2.7 m | 0.1 m/s |
| `y_axis_joint` | 0 → 1.3 m | 0.1 m/s |
| `z_axis_joint` | −0.4 → 0 m | 0.02 m/s |

---

## Packages

| Package | Contents |
|---|---|
| `farmbot_description` | URDF, meshes, Gazebo world, `ros2_control` config, RViz config, launch files, teleop / logger / plant-detector nodes, the CAD→URDF pipeline |
| `farmbot_genesis_moveit_config` | SRDF, KDL kinematics, joint limits, OMPL and Pilz pipelines, controller mapping, benchmark and coverage scripts (see Roadmap — not yet independently re-verified) |

---

## Regenerating the model

The kinematic URDF is generated, not hand-written:

```bash
python3 src/farmbot_description/scripts/generate_urdf.py
```

This reads `farmbot_genesis_detailed.urdf` — the raw 1,174-link CAD export,
kept in the repo as the authoritative geometric record — and consolidates
it into the 5-link model, classifying each part by axis using the checked-in
`onshape_part_categories.json`. Everything `generate_urdf.py` itself needs
is in the repo; no external tools or accounts.

> **Heads-up:** it overwrites `farmbot_genesis.urdf`, and the camera sensor
> and `<ros2_control>` blocks in that file are hand-appended — the generator
> does not emit them. Re-append both afterwards.

---

## Documentation

**[docs/DESIGN.md](docs/DESIGN.md)** — the full technical reference: the
CAD→URDF algorithm, `ros2_control` architecture, Gazebo integration,
node-by-node behavior, measured results, and a detailed, honest list of
known limitations and unresolved bugs.

---

## Credits

**Robot design and CAD: © [FarmBot Inc.](https://farm.bot)**, modeled in
Onshape and published under an open license as part of the
[FarmBot Genesis project](https://genesis.farm.bot). This repository
contains only the ROS 2 model, simulation, and control work built on top
of that CAD — it does not claim authorship of the physical robot design.

## License

Apache 2.0 — see [LICENSE](LICENSE).
