# FarmBot Genesis ROS 2 Digital Twin — Design and Implementation

**Author:** Sathvik · **Target:** ROS 2 Jazzy / Ubuntu 24.04 / Gazebo Sim 8 (Harmonic)

This is my technical reference for the repository: what it does, how each piece works, why I
made the non-obvious decisions I made, and what I've actually verified versus what I'm still
assuming.

I checked every factual claim here against the source when I wrote it, and gave the actual
measurement wherever I'd measured something rather than just describing it.

> **Verification status (2026-08-10):** this document covers the full intended design, including
> pieces that are implemented but that I haven't re-confirmed against a live run recently — I've
> marked those wherever relevant, and §14 (Known limitations) is where I keep an honest running
> list of everything still unresolved. If you want the short, strictly "verified working only"
> version, see the top-level `README.md` — this document is the detailed reference, not the
> trust boundary.

---

## Contents

1. [What this is](#1-what-this-is)
2. [The machine being modelled](#2-the-machine-being-modelled)
3. [Repository layout](#3-repository-layout)
4. [CAD → URDF pipeline](#4-cad--urdf-pipeline)
5. [Kinematic model](#5-kinematic-model)
6. [`ros2_control` architecture](#6-ros2_control-architecture)
7. [Gazebo simulation](#7-gazebo-simulation)
8. [RViz visualisation](#8-rviz-visualisation)
9. [MoveIt 2 motion planning](#9-moveit-2-motion-planning)
10. [Perception](#10-perception)
11. [Node reference](#11-node-reference)
12. [Running everything](#12-running-everything)
13. [Testing and CI](#13-testing-and-ci)
14. [Known limitations](#14-known-limitations)
15. [Future work](#15-future-work)
16. [References](#16-references)

---

## 1. What this is

The FarmBot Genesis is an open-source Cartesian (gantry) precision-agriculture
robot. Its official software — FarmBot OS, an Elixir/Lua/cloud stack — has no
simulator, no physics, and no interface to standard robotics tooling. You cannot
prototype a motion planner, a perception pipeline, or an autonomy behaviour
against it.

This workspace turns the Genesis into a ROS 2 digital twin:

| Gap | This repository's answer |
|---|---|
| No simulator | Gazebo Sim (Harmonic) physics, spawned from the generated URDF |
| CAD export is kinematically unusable — 1,174 links, 3 real joints | `generate_urdf.py` classifies every part by the axis it rides on and consolidates to 5 links / 3 prismatic joints, keeping all visual geometry |
| No standard motion-planning interface | Full MoveIt 2 config: SRDF, KDL IK, 23 OMPL planners, Pilz PTP/LIN/CIRC |
| No repeatable CAD→model pipeline | The consolidation is scripted and deterministic; re-running against a fresh export regenerates the model in seconds |
| No operator/debug tooling | Keyboard teleop with limit clamping, persistent joint/TF logger |

The result speaks the same topic and action interfaces a real Farmduino-based
hardware bridge would expose, so code written against the twin transfers.

---

## 2. The machine being modelled

Three orthogonal prismatic axes:

- **X** — the whole gantry rolls along two extrusion tracks spanning the bed,
  driven by two synchronised NEMA 17 steppers via GT2 belts.
- **Y** — a cross-slide carriage travels the gantry beam, third stepper, belt.
- **Z** — the tool head rides a **leadscrew**, fourth stepper. A leadscrew is
  self-locking under gravity but mechanically much slower than a belt — which is
  why Z's velocity limit is **1/5th** of X/Y throughout this model. That ratio is
  a real mechanical property, not a tuning choice.
- **Universal Tool Mount (UTM)** — magnetic pogo-pin interface at the base of the
  Z carriage for autonomous tool docking (seeder, nozzle, weeder, soil sensor,
  camera). Modelled as the fixed `tool_link` frame.

Every screw, zip tie and cable segment is a separate part in the manufacturer's
Onshape assembly, and therefore a separate `<link>` in the raw export. That
1,174-link file is the input to the pipeline below.

---

## 3. Repository layout

```
├── README.md                        Quick start
├── docs/
│   ├── DESIGN.md                    ← this file
│   └── planner_benchmark.{csv,md,png}   Checked-in OMPL benchmark results
├── Dockerfile, docker-compose.yml, docker/entrypoint.sh
├── .github/workflows/ci.yml
└── src/
    ├── farmbot_description/         Model + sim + control + perception + tooling
    │   ├── farmbot_genesis_detailed.urdf    RAW CAD export: 1,174 links
    │   ├── farmbot_genesis.urdf             GENERATED: 5 links, 3 prismatic joints,
    │   │                                    + camera sensor + <ros2_control> block
    │   ├── scripts/generate_urdf.py         *** core algorithm ***
    │   ├── scripts/simplify_collisions.py   mesh collisions → one box per link
    │   ├── config/ros2_control.yaml         controller manager @ 100 Hz
    │   ├── config/farmbot.rviz
    │   ├── launch/display.launch.py         RViz (+ optional viewer-only mode)
    │   ├── launch/gz_sim.launch.py          Gazebo physics + spawn + perception
    │   ├── src/*.py                         teleop, bridge, detector, logger, jsp
    │   ├── test/test_generate_urdf_classifier.py
    │   ├── worlds/farmbot_empty.world
    │   └── assets/                          194 STL meshes
    └── farmbot_genesis_moveit_config/   MoveIt 2 configuration
        ├── config/farmbot_genesis.srdf      planning group "gantry"
        ├── config/{kinematics,joint_limits,ompl_planning}.yaml
        ├── config/pilz_industrial_motion_planner.yaml
        ├── config/{controllers,initial_positions}.yaml
        ├── scripts/{benchmark_planners,coverage_path}.py
        └── launch/{demo,moveit_planning_execution}.launch.py
```

`farmbot_description` is the source of truth for shape and joints.
`farmbot_genesis_moveit_config` only *consumes* that URDF — it never redefines
geometry, only adds semantic and planning metadata.

---

## 4. CAD → URDF pipeline

```
Onshape assembly  ──(onshape-to-robot, external)──▶  farmbot_genesis_detailed.urdf
                                                     1,174 links, flat (all direct
                                                     children of one root)
                        │                                    │
             build_onshape_categories.py               generate_urdf.py
                        │                                    ▼
                        ▼                            farmbot_genesis.urdf
          onshape_part_categories.json          4 moving/fixed axis bodies +
          (part name → axis, from real          ~1,100 single-part sub-links
          Onshape subassembly membership)        (visual-only, fixed-jointed)
```

### 4.1 Stage 1 — CAD export (done once, upstream)

The raw model comes from FarmBot Inc's own public Onshape document via the
third-party [`onshape-to-robot`](https://github.com/Rhoban/onshape-to-robot)
exporter, configured to leave dynamics to this project, treat *Supporting
Infrastructure* as one rigid group rather than hundreds of parts, and map
three named Onshape mate connectors to the axes `x`/`y`/`z`.

That export is **checked in** as `farmbot_genesis_detailed.urdf` — 1,174 links
— and is the authoritative geometric record. It is never loaded at runtime;
only `generate_urdf.py` reads it.

Everything downstream of this point runs from the repository alone, with no
Onshape account, credentials or external tooling. Re-exporting from a revised
CAD assembly needs `onshape-to-robot` and API credentials set up separately;
that is outside what this repository can run on its own.

### 4.2 Stage 2 — Part classification

Each of the 1,174 links is sorted into `BASE`, `X_AXIS`, `Y_AXIS`, `Z_AXIS`, or
`EXCLUDE` (not part of the assembled machine at all). Two earlier approaches —
keyword-matching the part name, then snapping unmatched generic hardware to
the nearest classified part by raw CAD position — both shipped with real
parts on the wrong axis (see below). The current, authoritative source is
**`onshape_part_categories.json`**: which axis a part is on, read directly
from which named subassembly it actually sits in in the live Onshape
document (`Gantry` / `Cross-Slide` / `Z-Axis` / `Tracks` / `Supporting
Infrastructure` / `Loaded Toolbays` / `Loaded X-Axis Cable Carrier`), not
guessed from its name or position. `scripts/build_onshape_categories.py`
regenerates it (requires Onshape API credentials, same external-tooling
caveat as stage 1); `generate_urdf.py` looks a part up by name and, only if
a part is missing from the file, falls back to `categorize_part()` — a
deliberately minimal function (motor/encoder/pulley special cases, else
static `BASE`), not a keyword system dressed up to look complete. An
earlier keyword-matching version of this fallback covered every category
with confident-looking rules, and every one of those rules that mattered
was later found to directly contradict the real subassembly data (see the
three corrections below) — a wrong guess is worse than an honest,
visibly-wrong default, so it was deleted rather than patched. With the
current CAD export this fallback never actually fires: every part resolves
directly from the JSON.

Three things the subassembly lookup gets right that neither older approach
could:

- **`electronics_box`/`farmduino`/`raspberry_pi_4b`/push buttons are on
  `X_AXIS`.** The electronics box is physically mounted on the gantry, not
  the static frame — both the keyword list and the position heuristic had it
  on `BASE`.
- **`leadscrew_block` is on `Y_AXIS`, not `Z_AXIS`.** The leadscrew itself
  (which the Z motor spins) is in the Z-Axis subassembly; the block that
  threads onto it is anchored to the Cross-Slide.
- **`seeder`/`seed_bin`/`watering_nozzle`/`soil_sensor` are on `BASE`, not
  `Z_AXIS`.** They're the idle tools sitting in the static toolbay dock
  (`Loaded Toolbays`, which also holds the physical `3-Slot Toolbay` rack
  itself), not the currently-mounted tool. Only the UTM mount and camera —
  the hardware that's actually always on the toolhead — are in `Z-Axis`.

**Name-based axis overrides were tried for both cables and the main X-axis
belt strip, and reverted for both.** A cable is a flexible connector
spanning two axes, and its Onshape grouping (typically `Gantry`/`X_AXIS`,
wherever the electronics box sits) isn't which axis it functionally
terminates at — `motor_cable___y__...` reaches the Y motor, not the gantry.
A `cable_axis_override()` function once read the destination axis directly
out of each cable's own name (e.g. `___y__` → `Y_AXIS`) and forced it there
ahead of the JSON lookup, and `x_axis_belt` got the same treatment for the
same reason (its subassembly anchors it to the static frame, but it's
visibly the gantry's belt). Both looked right in isolation, but both broke
once `X_AXIS`/`Y_AXIS`/`Z_AXIS`'s *home positions* needed correcting away
from their raw CAD snapshot to keep each axis's rigid structure within
physical bounds (§4.3 below, `compute_x_axis_home_shift()` and its `y`/`z`
counterparts): every one of these overridden parts is a single rigid mesh
that was drawn assuming the axis it got forced onto sat at its *original,
unshifted* position. Once that axis's home moved — necessarily, to stop the
rigid structure from overshooting its rail/beam or clipping through the
bed — the override kept rigidly carrying the *entire* mesh along with the
now-relocated frame, and the far (CAD-snapshot) end of the mesh visibly
stretched/poked out past where it used to connect, since the mesh shape
itself has no idea the frame moved. I checked this directly: after
reverting, `y_axis_link`'s own collision bounding box — computed from
exactly the visual geometry now attached to it — shrank from
1.2 m × 0.196 m to 0.202 m × 0.16 m once the two stretched Y-cables came
off it. Both overrides are gone now; every part (cables and belt alike)
uses its real subassembly value, and accepts the resulting cosmetic
tradeoff — a cable or belt that doesn't perfectly track the axis it
functionally serves during live jogging — over a mesh that visibly detaches
from the frame it's rigidly welded to. The small `belt_clip`/
`belt_clip_dampener`/`belt_sleeve` hardware was never touched either way,
since those already have a legitimate `BASE`/`X_AXIS` split in the real data
reflecting their fixed-anchor vs. moving-clamp mount points.

Measured distribution: `BASE` 245, `X_AXIS` 575, `Y_AXIS` 112, `Z_AXIS` 178,
`EXCLUDE` 64 (shipping carton/straps, spare tools/hex keys, a loose
calibration card — none of it part of the assembled machine). 10 unit tests
pin the classifier's behaviour — the fallback's two motor/encoder/pulley
special cases, its static-`BASE` default, and the specific corrections
above (including that the belt and the Y/Z-destined cables now read
straight from the checked-in category file, with no override).

### 4.3 Stage 3 — Frame re-anchoring and per-part sub-links

Each part's visual/collision geometry is re-anchored from the raw assembly
frame into its axis link's frame (subtracting the axis reference origin for
Y and Z). The `z_axis_joint` origin is derived as `z_ref − y_ref`, giving
`(0.055, −0.011, 0.4525)`.

**`x_axis_joint` and `y_axis_joint` drive the CAD frame's Y and X axes
respectively — swapped from what their names suggest.** Measured directly
from mesh geometry: `supporting_infrastructure`'s `track_extrusion` parts (the
physical rails) span 4.9 m along the raw CAD frame's Y, only 1.77 m along X;
the gantry beam that bridges the rails is the mirror image, ~1.6 m wide in X
and compact in Y. `x_axis_joint` is "along the tracks" (2.7 m of travel) and
must therefore move along CAD-Y, not CAD-X; `y_axis_joint` is "along the
gantry beam" (1.3 m) and moves along CAD-X. An earlier version wired both to
their name-matching CAD axis directly (`x_axis_joint` → `(1,0,0)`,
`y_axis_joint` → `(0,1,0)`) — kinematically valid (`check_urdf` and the joint
limits don't know the difference) but physically wrong: jogging X drove the
gantry off the side of the rail instead of along it. Fixed by swapping both
joints' `<axis>` vectors; the reference-origin math above (still keyed to raw
CAD-space Y/Z) is unaffected since it operates on whichever raw axis a part's
own recorded position uses, not on which joint drives it.

**All three joints needed their home position corrected against real
physical bounds — the raw CAD export position was never a safe "home" for
any of them.** `y_axis_joint`/`z_axis_joint` anchor to a real CAD reference
part (`cross_slide_plate` / `z_axis_motor_mount`), which sounds like it
should be enough, but in both cases (and for `x_axis_joint`, which had no
anchor at all) the raw export position turned out to sit somewhere in the
*middle* of the available physical travel, not at a safe end — so driving
the joint's full declared range from there ran the moving assembly off (X,
Y) or through (Z) the structure it's meant to stay within. `generate_urdf.py`
now computes all three:

- `compute_x_axis_home_shift()`: centers `gantry_wheel_plate` (the part that
  actually rides the rail) within `track_extrusion`'s measured 3.0 m rail
  span, with equal margin (0.15 m) at both ends.
- `compute_y_axis_home_shift()`: centers `v_wheel` (one of the cross-slide's
  own contact wheels) within every `X_AXIS` part's measured raw-X extent
  (~1.5 m — the gantry beam the cross-slide rides on has no separately-named
  rail part the way `X_AXIS`'s own tracks do), with equal margin (~0.1 m) at
  both ends.
- `compute_z_axis_home_shift()`: unlike X/Y, Z's constraint is one-sided
  (there's no opposing wall to center between — just "don't go through the
  bed"), so this anchors the *lower* limit (fully down) to touch the bed
  surface exactly, using whichever `Z_AXIS` part sits lowest (the
  downward-facing camera, mounted low by design) as the reference. Before
  this fix the camera sat only ~0.07 m above the bed even at `Z=0`, and the
  full 0.4 m of downward travel drove it ~0.33 m *below* the bed surface.

All three verified against a full jog through the joint's declared range in
RViz after the fix — X (0–2.7 m) and Y (0–1.3 m) both stay within their
respective structures throughout, and Z's lowest point lands exactly on the
bed surface at full down travel rather than clipping through it. 10 unit
tests in `test_generate_urdf_kinematics.py` pin all three against the real
measured geometry (rail/beam extents from mesh vertex data, bed surface from
the soil mesh), including the fallback constants used if a future export is
missing any of the reference parts.

**Each part's `<visual>` becomes its own `<link>`, fixed-jointed to its axis
link, instead of being added directly as one of that axis link's own many
visuals.** RViz's `RobotModel` display only actually applies the *first*
`<visual>`'s `<material>` to an entire `<link>` — every other visual in that
same link renders using that first color regardless of its own `<material>`
tag (I checked this with a test link carrying red/green/blue box visuals, and
all three rendered red; every axis link's *entire* mesh set was rendering as a
flat shade of grey that exactly matched its own alphabetically-first part's
color). Consolidating ~112–575 parts onto each of 4 links, as the model did
before I diagnosed this, silently discarded every color but four. Giving
each part its own link is the same fix `onshape-to-robot`'s own
`useFixedLinks` option already applies at the CAD-export stage, for the same
reason — it's a standard workaround for this class of renderer limitation,
not something particular to this project. Collision stays consolidated
directly on the axis link (collision has no material/rendering concern, and
computing one box per axis needs it there — see 4.4).

This adds roughly 1,100 extra `<link>`/`<joint>` pairs that exist purely so
RViz colors correctly; `gz_sim.launch.py` prunes all of them back out for
Gazebo (see §7), which needs none of the per-part detail.

### 4.4 Collision simplification

`simplify_collisions.py` replaces every axis link's hundreds of concave mesh
collisions with a single axis-aligned bounding box computed from the true
world-space extent of that axis's visual vertices. Concave trimesh-vs-trimesh
collision between dynamic bodies is slow and unstable in any physics engine.
Since those vertices now live on per-part sub-links (4.3) rather than
directly on the axis link, the script walks each axis link's fixed-joint
descendants to gather them — recursively, though in practice one level deep
— rather than reading the axis link's own (now empty) `<visual>` list. Only
a link that directly owns fixed-jointed *leaf* part sub-links gets a box:
`base_link`'s only fixed child is `supporting_infrastructure` itself, which
is *not* a leaf, so without this check `base_link` would transitively reach
the same descendants and get a second, redundant box duplicating
`supporting_infrastructure`'s.

Additionally, `gz_sim.launch.py` strips the collision boxes from
`supporting_infrastructure` and `x_axis_link` at launch time: those boxes overlap
the moving axes (gantry wheels sit on tracks by design), and the resulting
penetration made the solver apply large separation forces, visible as jerky
bumping. The infrastructure is bolted to the world, so it needs no contact.

---

## 5. Kinematic model

```
base_link (root, no <inertial>)
├── supporting_infrastructure   fixed        30.0 kg,  I = (5.0, 5.0, 5.0)
└── x_axis_link                 prismatic X  15.0 kg,  I = (2.0, 0.1, 2.0)
    └── y_axis_link             prismatic Y   5.0 kg,  I = (0.06, 0.05, 0.05)
        └── z_axis_link         prismatic Z   3.0 kg,  I = (0.25, 0.25, 0.01)
            ├── tool_link       fixed         0.1 kg   ← MoveIt tip frame (UTM)
            └── camera_link     fixed        0.05 kg   ← downward camera
```

This is the *kinematic* tree — the 7 links that matter for motion, control,
and planning. `supporting_infrastructure`, `x_axis_link`, `y_axis_link`, and
`z_axis_link` also each have ~112–575 further fixed-jointed children, one per
CAD part, purely so each part's own color renders correctly (§4.3); nothing
in ros2_control, MoveIt, or Gazebo treats those as separate bodies.

| Joint | Axis | Range | Velocity | Effort |
|---|---|---|---|---|
| `x_axis_joint` | (0,1,0) | 0 → 2.7 m | 0.1 m/s | 1000 |
| `y_axis_joint` | (1,0,0) | 0 → 1.3 m | 0.1 m/s | 1000 |
| `z_axis_joint` | (0,0,1) | −0.4 → 0 m | 0.02 m/s | 500 |

`x_axis_joint`/`y_axis_joint`'s axis vectors are swapped relative to what
their names might suggest — see §4.3 for why: the CAD frame's own X and Y
happen not to line up with "along the tracks" / "along the gantry beam".

`base_link` deliberately carries **no `<inertial>` element**. KDL ignores inertia
on the root link and the fixed `supporting_infrastructure` child immediately
below carries the real stationary mass. `check_urdf` and Gazebo each emit a
benign warning about the missing root inertia; adding a token one would not
change any computed dynamic.

Inertias are engineering estimates chosen to be physically consistent (each
principal moment ≤ the sum of the other two), not CAD mass properties.

**Why this is an easy planning problem:** all three joints are prismatic and
mutually orthogonal, so joint space *is* Cartesian task space. No rotational
coupling, no singularities, forward and inverse kinematics are linear maps. This
is why KDL converges essentially instantly.

---

## 6. `ros2_control` architecture

`config/ros2_control.yaml` runs the controller manager at **100 Hz** with five
controllers, all of which are actually spawned by some launch file:

| Controller | Type | Command interface | Purpose |
|---|---|---|---|
| `joint_state_broadcaster` | JointStateBroadcaster | — (read-only) | Publishes `/joint_states` from live hardware/sim state |
| `gantry_controller` | JointTrajectoryController | position, 3 joints together | `FollowJointTrajectory` — this is what MoveIt talks to |
| `x_axis_position_controller` | JointGroupPositionController | position, `x_axis_joint` | Direct single-axis command (teleop) |
| `y_axis_position_controller` | same | position, `y_axis_joint` | ″ |
| `z_axis_position_controller` | same | position, `z_axis_joint` | ″ |

### 6.1 The hardware-plugin placeholder

The URDF's `<ros2_control><hardware><plugin>` is the literal string
`$(ros2_control_hardware_plugin)`. Each launch file substitutes it before
publishing `robot_description`:

- `gz_sim.launch.py` → `gz_ros2_control/GazeboSimSystem` (physics-backed)
- `moveit_planning_execution.launch.py` → `mock_components/GenericSystem`
  (mirrors commanded position back as state instantly, no physics)

One URDF, two hardware backends, differing only in which string is substituted.

### 6.2 Why `gantry_controller` commands position only

The obvious-looking `command_interfaces: [position, velocity]` is actively wrong
against `gz_ros2_control`. A joint cannot be driven from two command interfaces
at once, and claiming both made `GazeboSimSystem` behave inconsistently per
joint. Measured on this robot:

| Command | Before (pos + vel) | After (pos only) |
|---|---|---|
| `x_axis_joint` → 0.30 | **never moved** | 0.3000, exact |
| `y_axis_joint` → 0.30 | overshot to **0.3723** | 0.3000, exact |
| mid-motion tracking error | — | ≤ 0.005 m |

`mock_components/GenericSystem` mirrors whatever is written straight back as
state, so this configuration looks perfectly healthy on the mock path — **only
live physics exposes it**. Velocity remains a *state* interface for feedback.

This same fix (removing the duplicate `<command_interface name="velocity">`
from the URDF's `<ros2_control>` hardware block, not just from
`gantry_controller`'s own YAML config) is necessary for the per-axis position
controllers too — but on its own it is **not sufficient**: see §6.2.1 and
§7's world-anchor transform for the two other bugs that also had to be fixed
before teleop mode's direct commands actually moved anything against live
physics. The table above predates those two fixes; take it as documenting
*this specific* interface bug in isolation, not a complete account of
everything needed for the physics path to work.

### 6.2.1 `gz_ros_control`'s `position_proportional_gain` needs raising

`gz_ros2_control`'s `GazeboSimSystem` drives a position-commanded joint by
computing `velocity = position_error * position_proportional_gain *
controller_manager_update_rate` every control cycle — it is not a direct
kinematic teleport. The parameter defaults to `0.1` and is **not** set via
the URDF's `<ros2_control>` block (a `<param>` there is silently ignored);
it must be set under a top-level `gz_ros_control:` key in the YAML file
already referenced by the URDF's `<gazebo><plugin><parameters>` tag — a
separate ROS node name from `controller_manager`, despite loading in the
same process — I only confirmed this by watching the log line
`[gz_ros_control]: The position_proportional_gain has been set to: 0.1`
refuse to change until I moved the parameter to the correct node namespace.

The default of `0.1` left every joint on this robot completely unresponsive
to position commands against live physics — not just slow, zero measurable
movement over 35+ seconds of continuous commanding at any position error.
`config/ros2_control.yaml` now sets `gz_ros_control.ros__parameters.
position_proportional_gain: 100.0`, applied uniformly to all three axes
(the parameter is hardware-wide, not per-joint). With it, `x_axis_joint` →
0.30 and `y_axis_joint` → 0.10 both settle to within 0.001 m and stay there.

**`z_axis_joint` does not converge and is a known, unresolved bug**, not a
tuning nuance. Commanding `z_axis_joint` → -0.20 produces a sustained
oscillation, repeatedly swinging roughly between -0.22 and -0.37 with no
sign of damping even after 50+ seconds of continuous commanding — confirmed
via direct `/joint_states` sampling on a live run, not a one-off reading.
This was originally (incorrectly) documented as "overshoots then converges
within 20 seconds"; that was wrong, based on an insufficiently long
observation window. Two hypotheses were tested and both failed to fix it:

- Lowering `position_proportional_gain` from 100 to 20 (hardware-wide, so
  also affects X/Y) — oscillation persisted, just slower.
- Raising `z_axis_joint`'s effort limit from 500 to 5000 (10x, tested by
  directly editing the URDF, not committed) — oscillation was essentially
  unchanged.

X and Y are horizontal (no gravity component along their travel axis); Z is
vertical and gravity-loaded, which is the one structural difference and the
likely root cause, but the exact mechanism (interaction between
`GazeboSimSystem`'s velocity-command formula, the physics engine's
enforcement — or non-enforcement — of the joint's declared velocity limit,
and gravity) was not isolated. This needs real investigation (per-joint gain
support, a different controller strategy for Z, or gravity compensation) and
is out of scope for this pass — **tracked as future work, not shipped as
fixed.** See `test/CHECKLIST.md` fix log for the live debugging session.

### 6.3 Goal tolerances are load-bearing

`JointTrajectoryController` treats an absent per-joint `goal` tolerance as "no
constraint" and will report `Goal reached, success!` purely for having run the
trajectory to completion. During bring-up it did exactly that while
`x_axis_joint` sat 0.4 m from target. The config now sets 0.02 m on X/Y and
0.01 m on Z, so a failed execution is reported as a failure.

### 6.4 Two command pathways, mutually exclusive

The *planned-motion* pathway (MoveIt → `FollowJointTrajectory` →
`gantry_controller`) and the *direct-command* pathway (teleop → per-axis position
controllers) mirror how an operator console and an autonomy stack coexist on real
hardware.

They cannot run simultaneously: all four controllers claim the **position command
interface of the same three joints**, and the resource manager permits exactly one
active claim per interface. Spawning both leaves the second set inactive with a
resource-conflict error. `gz_sim.launch.py`'s `control_mode` argument selects
between them.

---

## 7. Gazebo simulation

`gz_sim.launch.py` invokes the `gz sim` binary directly via `ExecuteProcess`
rather than including `ros_gz_sim`'s own launch file — that wrapper rebuilds the
environment into a fresh dict, dropping `GZ_IP` and sometimes handing down an
empty `GZ_SIM_RESOURCE_PATH`.

Four text-level transforms are applied to the URDF before any node sees it:

1. `$(find farmbot_description)` → a literal filesystem path (the
   `gz_ros2_control` plugin does no `package://` resolution itself).
2. `$(ros2_control_hardware_plugin)` → `gz_ros2_control/GazeboSimSystem`.
3. Every axis link's hundreds of per-part sub-links collapse to a single box
   visual on the axis link itself, matching its `<collision>` box, and the
   (now visual-less) per-part sub-links and the fixed joints connecting them
   are removed outright rather than merely emptied. This is necessary, not
   cosmetic: `gz_ros2_control` re-passes the whole `robot_description` as a
   command-line style parameter override when starting its internal
   controller manager, and `rcl`'s parser cannot handle a string that large
   — leaving ~1,100 empty `<link>`/`<joint>` pairs in place (they exist
   solely so RViz applies each part's own material, see §4.3) would defeat
   the same size reduction this step exists for. It also keeps Gazebo's
   renderer light on integrated graphics. RViz is untouched and always shows
   full CAD detail, each part in its own correct color.
4. `_anchor_base_link_to_world()` adds a `<link name="world"/>` and a
   `<joint type="fixed">` from it to `base_link`. Without this, `base_link`
   (the URDF root) has no parent joint at all, and Gazebo/SDF gives an
   unanchored root link a free 6-DOF body relative to the world — gravity
   then applies to it like any other dynamic body. I confirmed this myself:
   running `gz model -m farmbot_genesis -p` twice a few seconds apart during a
   live session showed the whole model's world-frame pose actively
   drifting and tumbling (translation *and* rotation both changing), and
   every position command sent to the teleop position controllers was
   completely unresponsive — 0.0 measured joint movement over 35+ seconds
   of continuous commanding — because the physics engine was spending its
   effort on an unconstrained falling/tumbling rigid body, not on driving
   the prismatic joints riding along with it. Standard URDF-to-Gazebo
   boilerplate for a stationary-base robot; the MoveIt SRDF's own "virtual
   joint" (§9.1) already documents that `base_link` is bolted down and does
   not drive around, but that only matters for planning and was never
   wired into what actually gets spawned into Gazebo until now. RViz's own
   `display.launch.py` needs no equivalent change: its
   `world`→`base_link` `static_transform_publisher` is a TF-only
   convention for visualisation, unrelated to Gazebo's physics/spawn step.

### 7.1 Environment requirements

- `GZ_SIM_SYSTEM_PLUGIN_PATH` must include **`/opt/ros/jazzy/lib`** as well as
  the vendor path — `libgz_ros2_control-system.so` ships with ROS, not with
  Gazebo's vendor tree.
- `GZ_IP=127.0.0.1` is required when a `docker0` interface is present, or it
  steals the gz-transport binding.
- The world must declare `Physics`, `UserCommands`, `SceneBroadcaster` and
  `Sensors` system plugins explicitly. Gazebo Classic loaded these implicitly;
  Gazebo Sim does not.

### 7.2 Controller spawn timing

The controller manager is created by the `gz_ros2_control` plugin only once the
model exists in the world, so the spawners are deferred behind a
`TimerAction(period=5.0)`. Gating on the spawn process's exit instead would be
tighter but is not sufficient — `create` returns as soon as the spawn *request*
is accepted, which is earlier than the plugin's controller manager appearing.

### 7.3 Headless by default

Gazebo is launched with `-s` (server only) — **no Gazebo window appears**.
Physics, sensors and `ros2_control` are identical either way; only the renderer
differs. Headless is the default because Gazebo Sim's renderer is the least
reliable component on integrated graphics under Wayland, and because the GUI and
server share a process group here — a crashed renderer takes the simulation with
it.

The intended way to watch the robot is RViz, which renders full CAD detail:

```bash
ros2 launch farmbot_description display.launch.py viewer_only:=true use_sim_time:=true
```

`gui:=true` opts into Gazebo's own window.

### 7.4 `control_mode`

```bash
ros2 launch farmbot_description gz_sim.launch.py                          # teleop (default)
ros2 launch farmbot_description gz_sim.launch.py control_mode:=trajectory # MoveIt execution
```

`teleop` spawns the three per-axis position controllers. `trajectory` spawns
`gantry_controller` instead. See §6.4 for why these are exclusive.

### 7.5 Measured behaviour

Joint states publish at ~99 Hz, camera at ~10–12 Hz against a 15 Hz nominal on
integrated graphics, `/clock` bridged and tracked to within 0.01 s. Teleop
commands settle with ~0 spread — no residual oscillation.

---

## 8. RViz visualisation

`display.launch.py` has two modes.

**Standalone (default).** Brings up its own `robot_state_publisher`,
`world→base_link` static transform, joint source and RViz, with full CAD mesh
detail. `use_gui:=true` (default) gives the interactive slider panel;
`use_gui:=false` swaps in `joint_state_publisher_node.py`, which listens on the
same per-axis topics `teleop_keyboard.py` publishes to.

**Viewer-only.** `viewer_only:=true use_sim_time:=true` starts *only* RViz and the
motion logger, for attaching to a running Gazebo session.

Launching the standalone mode alongside Gazebo is a real failure, not a style
preference: it starts a second `robot_state_publisher` on the same `/tf` tree, a
second static transform, and a `/joint_states` publisher reporting the
*commanded* position while `joint_state_broadcaster` reports the *simulated* one.
RViz interleaves the two disagreeing sources and logs
`Detected jump back in time. Resetting RViz.` continuously.

---

## 9. MoveIt 2 motion planning

### 9.1 SRDF

The `gantry` group is declared as a **chain** from `base_link` to `tool_link`, so
the group has a well-defined tip — the UTM, where a seeder or nozzle actually
attaches, and the frame Cartesian goals refer to. A virtual joint anchors
`base_link` to `world` (the machine is bolted to the bed, it does not drive
around). Six `disable_collisions` pairs cover the permanently interlocked axis
links. A `home` group state at (0,0,0) gives RViz a one-click return.

No `<end_effector>` is declared. An SRDF end-effector must name a *separate*
group holding the gripper links with the arm group as its parent; pointing one at
`gantry` itself made `move_group` log
`Could not identify parent group for end-effector 'tool'` on every start. The
gantry carries interchangeable UTM tools, none modelled as actuated links, so
there is no such group to name.

### 9.2 Jazzy pipeline parameter format

MoveIt 2.12 takes the plugin and both adapter chains as **string arrays**. The
Humble-era singular `planning_plugin` string and space-separated
`request_adapters` string make `move_group` abort at startup with:

```
terminate called after throwing an instance of 'rclcpp::ParameterTypeException'
  what():  expected [string_array] got [string]
```

Adapters were also renamed (`default_planning_request_adapters/Check*` and
`Validate*`, not `default_planner_request_adapters/Fix*`), and time
parameterisation moved from the request chain to the **response** chain. Left in
the request chain, planned trajectories come back untimed and `gantry_controller`
rejects them on execute.

### 9.3 OMPL

23 planners, default `RRTConnect`, each carrying its full upstream parameter set
from `moveit_configs_utils`' `ompl_defaults.yaml` (a bare `type:` is not enough).
`longest_valid_segment_fraction: 0.005` gives ~5 mm collision-checking
resolution; `projection_evaluator: joints(x_axis_joint, y_axis_joint)` projects
onto the X–Y plane for the KPIECE/EST/PDST/SPARS family.

Sampling-based planning is over-powered for an empty scene — a straight line
would do — and becomes genuinely useful once the planning scene gains obstacles
such as keep-out volumes over planted rows.

### 9.4 Pilz

`CommandPlanner` with PTP (time-optimal joint-space, trapezoidal profile), LIN
(straight-line Cartesian) and CIRC (circular arc). Deterministic closed-form
generators, so identical start/goal pairs give exactly repeatable trajectories —
valuable for validating simulated against physical motion, and a natural fit for
the grid-like motion a farming gantry performs.

`cartesian_limits.max_trans_vel` is 0.02 m/s, conservatively matched to the
slowest joint so no per-joint limit can be exceeded regardless of direction.
This is why a full 2.7 m LIN traverse takes minutes, not seconds — measured at
**270.2 s** for 2.7 m at 0.5 velocity scaling, matching 0.01 m/s exactly.

> Pilz rejects a request whose velocity scaling is left at the 0.0 default with
> `Velocity scaling not in range [0.0001, 1]`. RViz's panel sets it; code calling
> `/move_action` directly must set it explicitly.

### 9.5 Execution paths

**Mock hardware (no simulator):**
```bash
ros2 launch farmbot_genesis_moveit_config demo.launch.py
```
Starts `move_group`, RViz, a standalone `ros2_control_node` on
`mock_components/GenericSystem`, and spawns `joint_state_broadcaster` +
`gantry_controller`. Plans **and executes** — the `FollowJointTrajectory` server
is present.

**Live physics:**
```bash
ros2 launch farmbot_description gz_sim.launch.py control_mode:=trajectory
ros2 launch farmbot_genesis_moveit_config moveit_planning_execution.launch.py attach_to_sim:=true
```
Both halves are required. Without `control_mode:=trajectory` the Gazebo session
never spawns `gantry_controller` and MoveIt's action server does not exist.
`attach_to_sim:=true` suppresses MoveIt's own controller manager,
`robot_state_publisher` and world transform, leaving exactly one of each, and
follows the simulation clock.

I checked this myself: OMPL `RRTConnect` and Pilz `PTP` both plan and execute against DART,
landing on target and traversing 400 and 250 distinct intermediate positions
respectively — a real physics ramp, not a mock snap.

### 9.6 Benchmark and coverage scripts

**`benchmark_planners.py`** sends random joint-space goals to each of the 23 OMPL
planners (`plan_only=True`, 5 s budget) and writes
`docs/planner_benchmark.{csv,md,png}`. As of the checked-in run (2 trials each),
twenty of twenty-three solve 100% of goals. Tree-based planners (`ProjEST`,
`RRT`, `KPIECE`, `TRRT`, `BiTRRT`, `PDST`, `EST`) are all under 16 ms mean; the
asymptotically-optimal and roadmap variants spend their whole 5 s budget trying to
improve on a solution the cheap planners found immediately.

Three exceptions are recorded rather than hidden:

- **`FMT` (50%)** — intermittently **segfaults its own planning thread inside
  OMPL**. `move_group` survives (only the worker dies) but the goal never
  returns. An upstream fault, not misconfiguration: it reproduces with the full
  upstream parameter set. Every trial is now timeout-bounded so one crashed
  planner cannot wedge the run.
- **`BFMT` (0%)** and **`LazyPRM` (0%)** — return `MoveItErrorCodes::FAILURE`
  every trial. Left in the set deliberately: the point of benchmarking the whole
  suite is to learn which members are usable on this kinematics, and a planner
  that reliably fails is a result.

**`coverage_path.py`** generates a boustrophedon (serpentine) sweep over the X/Y
range at fixed Z and drives the gantry through it with plan-and-execute Pilz
`LIN` goals — the primitive a real seeding grid, watering route or scan sweep
would run on. X direction reverses on alternate rows so consecutive waypoints are
always adjacent.

Both require `move_group` already running.

---

## 10. Perception

A native Gazebo Sim camera sensor is declared on `camera_link` (640×480,
15 Hz nominal, 1.047 rad horizontal FOV, 0.05–3.0 m clip), pointing down. Gazebo
Sim has no per-sensor ROS plugin like Classic's `libgazebo_ros_camera.so`; the
world's `Sensors` system plugin publishes straight onto gz-transport, and
`ros_gz_bridge` maps it to `/farmbot/camera/image_raw`.

`plant_detector.py` thresholds that feed in HSV for green vegetation and
publishes a coverage percentage plus an annotated debug image. It is deliberately
a classical-CV baseline, not a trained model — it exists to demonstrate the
sensor end-to-end: image in, an agronomically meaningful signal out.

The camera's pose is an approximate "look straight down" (pitch +90°), adequate
for a perception demo but **not** calibrated extrinsics.

---

## 11. Node reference

| Node | Package | Role |
|---|---|---|
| `teleop_keyboard.py` | description | W/S = X±, A/D = Y±, Q/E = Z±, R = home, ESC = quit. Clamps to joint limits so an operator cannot command out of range. Enters cbreak mode once for the session — switching per keypress uses `TCSAFLUSH`, which discards the very keystroke that woke `select()`. |
| `teleop_position_bridge.py` | description | Relays teleop's plain `Float64` per-axis topics to each position controller's `Float64MultiArray` `commands` topic, so teleop drives real physics unchanged. |
| `joint_state_publisher_node.py` | description | Fallback `/joint_states` at 50 Hz from the same per-axis topics, for RViz-only use with no controller running. |
| `plant_detector.py` | description | HSV vegetation segmentation → coverage % + debug image. |
| `motion_logger.py` | description | Appends every `/joint_states` and `/tf` sample to a timestamped file under `~/farmbot_logs/`. |
| `benchmark_planners.py` | moveit_config | Benchmarks all 23 OMPL planners. |
| `coverage_path.py` | moveit_config | Serpentine coverage sweep via Pilz LIN. |

All nodes use `rclpy.try_shutdown()` rather than `rclpy.shutdown()`, so a node
that is torn down by a launch shutdown does not raise on an already-stopped
context.

---

## 12. Running everything

### Docker

```bash
xhost +local:docker
docker compose up
```

The image installs every apt package the launch files need up front and
guarantees a **space-free workspace path** inside the container:
`resource_retriever` hands mesh `file://` URIs straight to libcurl, which rejects
unencoded spaces — and this repository's own parent directory contains one.
I ran every `docker build`/`docker compose up`/`docker compose run`
command in this section from a path containing a space myself, and none of
them cared.

`docker-compose.yml` also mounts `/dev/dri` — the host's GPU render device.
Without it, RViz still opens a window on the host display (X11 forwarding
alone is enough for that), but every frame fails to render: Mesa logs
`Failed to query drm device` / `failed to load driver`, and the window stays
blank black instead of showing the model. I checked both sides of this: the exact same
`docker compose up` with `/dev/dri` unmounted reproduces the blank window;
mounting it restores `OpenGl version: 4.6` and full rendering. Irrelevant on
an NVIDIA host using the proprietary driver (use the
`nvidia-container-toolkit` runtime instead), but required on Intel/AMD/Mesa.

Override the default command to run something else:
```bash
docker compose run farmbot ros2 launch farmbot_description gz_sim.launch.py
```

### Native

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash

ros2 launch farmbot_description display.launch.py                 # RViz + sliders, full mesh detail
ros2 launch farmbot_description gz_sim.launch.py                  # Physics + camera + detector
ros2 run    farmbot_description teleop_keyboard.py                # Keyboard jogging
ros2 launch farmbot_genesis_moveit_config demo.launch.py          # MoveIt plan + execute (mock)

# RViz attached to a running Gazebo session
ros2 launch farmbot_description display.launch.py viewer_only:=true use_sim_time:=true

# MoveIt executing against live physics
ros2 launch farmbot_description gz_sim.launch.py control_mode:=trajectory
ros2 launch farmbot_genesis_moveit_config moveit_planning_execution.launch.py attach_to_sim:=true
```

Regenerating the kinematic URDF after a fresh CAD export:
```bash
python3 src/farmbot_description/scripts/generate_urdf.py
```
This **overwrites** `farmbot_genesis.urdf` and drops the hand-appended camera
sensor and `<ros2_control>` block — see §14.

---

## 13. Testing and CI

`colcon test` runs **76 tests**: the 10-case classifier suite, the 10-case
X/Y/Z home-anchor suite, the 3-case Gazebo world-anchor suite, plus the
standard ament lint set (flake8, pep257, `lint_cmake`, `xmllint`, copyright
headers) across both packages. All three custom pytest suites must be
registered in `farmbot_description/CMakeLists.txt` via
`ament_add_pytest_test` to actually run under `colcon test` — a suite that
exists as a file but isn't registered there passes silently by never
running at all, which is exactly how `test_generate_urdf_kinematics.py` sat
unregistered (and therefore never part of any CI run) for one commit in
this project's own history before being caught during Session 5 QA. If
`colcon test`'s reported total doesn't match the count in `## Test` in
`README.md`, check this file first.

Verification layers used during development:

1. **Static URDF validity** — `check_urdf` confirms a single connected acyclic
   tree: `base_link → x_axis_link → y_axis_link → z_axis_link → {camera_link, tool_link}`,
   with `supporting_infrastructure` as a fixed sibling.
2. **Classifier unit tests** — real part names from `assets/`, pinning the
   priority ordering that resolves the ambiguous cases.
3. **Kinematic/TF validation** — slider sweeps confirm axis directions and hard
   stops; teleop clamping verified by jogging past each limit.
4. **Functional planning** — OMPL and Pilz goals planned and executed on both
   hardware backends; out-of-limit goals confirmed to be **clamped** (x = 5.0
   plans to 2.7), not violated.
5. **Regeneration** — `generate_urdf.py` run against a copy still produces a
   `check_urdf`-valid file.

CI (`.github/workflows/ci.yml`) runs on every push/PR to `main`/`master`:
`rosdep install` → `colcon build` → `colcon test` → `cmakelint` → `flake8 src` →
`check_urdf`. Note CI resolves dependencies via `rosdep` while the Dockerfile
uses a hardcoded apt list — both must agree.

---

## 14. Known limitations

1. **Joint travel limits are CAD-derived, not hardware-verified.** Bed sizes
   differ between Genesis and Genesis XL.
2. **No hardware-in-the-loop validation.** Farmduino firmware, stepper stall
   detection and encoder feedback are not modelled; motion is assumed ideal.
3. **Masses and inertias are engineering estimates**, not CAD mass properties.
   Adequate for position-controlled planning work, insufficient for
   dynamics-sensitive studies such as belt-compliance analysis.
4. **The classifier is coupled to `onshape_part_categories.json`, which is a
   snapshot, not a live query.** A CAD revision that adds, renames, or
   re-homes parts needs `scripts/build_onshape_categories.py` re-run (Onshape
   API credentials required, same external-tooling caveat as the CAD export
   itself) before `generate_urdf.py` will classify the new/changed parts
   correctly; until then `categorize_part()`'s minimal fallback applies (a
   printed warning, motor/encoder/pulley special cases, else the static
   `BASE` link) rather than a guess dressed up to look complete. The
   failure mode is cosmetic (mesh placement, visibly wrong if
   it fires — a new part sitting frozen on the base while its neighbours
   move), never kinematic, and 10 tests pin this fallback's own behaviour
   directly.
5. **The camera sensor and `<ros2_control>` block are hand-appended XML, not
   emitted by `generate_urdf.py`.** Re-running the generator silently drops both.
   Nothing catches this at build time — only a runtime failure
   (`$(ros2_control_hardware_plugin)` left unsubstituted, or no `camera_link`).
6. **The plant detector is an HSV threshold and the world has no vegetation**, so
   `/farmbot/plant_detector/coverage` reads 0% — a working signal with nothing to
   measure yet.
7. **No PID gains are tuned for `gz_ros2_control`.** Joints show a small
   transient overshoot (~0.03 m on Y) settling within ~1.5 s. Sending a new
   trajectory goal immediately after the previous one can intermittently abort
   with `goal_time_tolerance exceeded`. MoveIt paces its goals, so this is not
   hit in normal use.
8. **`docs/planner_benchmark.*` is a checked-in snapshot**, not regenerated by
   CI. Re-run `benchmark_planners.py` after any planning-relevant config change.
9. **Camera extrinsics are approximate**, not re-derived from CAD.
10. **`display.launch.py viewer_only:=true` shows collision boxes, not full
    CAD mesh detail.** It reuses whichever `robot_description`
    `gz_sim.launch.py`'s own `robot_state_publisher` already published —
    which is always the box-simplified one (§7), since that's the only
    description a live Gazebo session has on `/robot_description`. I tried a fix
    (a second `robot_state_publisher` publishing full detail on a
    dedicated topic, with `joint_states` remapped away so it never
    touches `/tf`) and ended up reverting it: it registered as a genuine
    `/tf` publisher despite the remap (`ros2 topic info /tf --verbose`)
    and reproduced the exact `Detected jump back in time` TF-conflict
    storm this whole pattern exists to avoid — I only caught that live,
    my own isolated testing of the fix beforehand hadn't reproduced it. Standalone
    mode (`display.launch.py` with no `viewer_only`) is unaffected and
    always shows full detail; the workaround for now is to jog via
    `teleop_keyboard.py`/direct topic commands and read state off
    `/joint_states` or `ros2 control list_hardware_interfaces` rather
    than relying on `viewer_only` for anything beyond a rough visual
    sanity check.
11. **`z_axis_joint` oscillates and never settles under teleop-mode's direct
    position commands against live physics.** X and Y converge cleanly
    (within 0.001 m) with `gz_ros_control`'s `position_proportional_gain:
    100.0` (§6.2.1), but Z — the one gravity-loaded, vertical axis — sustains
    a large, undamped swing (roughly -0.22 to -0.37 for a -0.20 target) with
    no sign of settling after 50+ seconds. I tried lowering the gain to 20
    and separately raising Z's effort limit 10x (500→5000), live, and neither
    fixed it — so this isn't simple gain/effort tuning. I haven't isolated
    the root cause yet, though my guess is it's somewhere in how
    `GazeboSimSystem`'s velocity-command formula interacts with gravity and
    the joint's declared velocity limit. `gantry_controller` (the
    `JointTrajectoryController` MoveIt uses) is a separate code path and I
    haven't confirmed whether it has the same problem — check Z's behavior
    there independently rather than assuming this carries over. Until I fix
    this, treat direct per-axis teleop control of Z via
    `x/y/z_axis_position_controller` as non-functional.
12. **I haven't verified trajectory-mode MoveIt planning
    (`moveit_planning_execution.launch.py attach_to_sim:=true`) end-to-end
    against live physics.** I stopped partway through QA on 2026-08-10 — no
    real-robot validation path on my dev laptop, and every layer I dug into
    needed its own fix. Three separate issues I confirmed live, none fixed
    yet:**
    - Two nodes publish `/robot_description` (Gazebo's `robot_state_publisher`,
      box-simplified, and `move_group`, full 1115-link CAD detail). Both use
      `TRANSIENT_LOCAL` depth-1 QoS, so a late subscriber (RViz) only sees
      whichever published last — usually `move_group`'s full-detail version.
      Gazebo's `robot_state_publisher` only publishes `/tf` for its own
      simplified link set, so the 1100+ extra links in the full-detail model
      have no resolvable transform: RViz's `RobotModel` display shows
      `Status: Error` and renders as flat red collapsed geometry. I think
      this is cosmetic (MoveIt's planner uses its own in-memory model, not
      the RViz render), but I haven't confirmed it since planning itself
      failed first (below).
    - `farmbot_genesis_moveit_config`'s `moveit_planning_execution.launch.py`
      launches `rviz2` with no `-d <file>.rviz`, so `RobotModel` and the
      `MotionPlanning` panel aren't present by default and I had to add
      them manually every launch (`MotionPlanning` is an `rviz_common::Display`
      plugin, not a Panel — it doesn't show up under "Panels → Add New Panel",
      which tripped me up until I found it under the Displays panel's own
      "Add" button instead). A checked-in `config/moveit.rviz` would fix
      this.
    - RViz's MotionPlanning panel defaults to the `pilz_industrial_motion_
      planner` pipeline in its Context tab, not `ompl`. The default "Plan"
      click sends an empty planner ID, which Pilz rejects outright
      (`Cannot service planning request because planner ID '' does not
      exist`) since Pilz requires an explicit LIN/PTP/CIRC planner ID that
      the default query never sets. I think switching to `ompl` in the
      Context tab is the fix, but I haven't completed or verified it.

    I don't know whether `z_axis_joint`'s oscillation from item 11 above
    carries over into `gantry_controller`'s trajectory execution — planning
    never got far enough for me to test it. Don't assume either way.

---

## 15. Future work

- Convex-decomposed collision proxies, so dense per-plant keep-out zones stay
  cheap to collision-check.
- Vegetation in the simulated world, giving the plant detector something real to
  measure, and a learned detector behind the same topic.
- Hardware-in-the-loop against a Farmduino bridge, comparing simulated and
  physical trajectories for the deterministic Pilz primitives.
- Tuned `gz_ros2_control` gains and CAD-derived mass properties for
  dynamics-faithful simulation.
- Agronomic task planning built on `coverage_path.py` — seeding grids, watering
  routes, multispectral scan sweeps referenced to `tool_link`.

---

## 16. References

1. FarmBot Inc., "FarmBot Genesis Documentation," https://genesis.farm.bot
2. S. Macenski, T. Foote, B. Gerkey, C. Lalancette, W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, 2022.
3. D. Coleman, I. Sucan, S. Chitta, N. Correll, "Reducing the barrier to entry of complex robotic software: a MoveIt! case study," *J. Software Engineering for Robotics*, vol. 5, no. 1, pp. 3–16, 2014.
4. I. A. Sucan, M. Moll, L. E. Kavraki, "The Open Motion Planning Library," *IEEE Robotics & Automation Magazine*, vol. 19, no. 4, pp. 72–82, 2012.
5. N. Koenig, A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," *Proc. IEEE/RSJ IROS*, 2004, pp. 2149–2154.
6. S. Chitta et al., "ros_control: A generic and simple control framework for ROS," *JOSS*, vol. 2, no. 20, p. 456, 2017.
7. T. Duckett et al., "Agricultural robotics: The future of robotic agriculture," *UK-RAS White Papers*, 2018.
8. Rhoban team, "onshape-to-robot," https://github.com/Rhoban/onshape-to-robot
9. J. F. Petri et al., "FarmBot_ROS2: A ROS 2 alternative to FarmBot OS," AURA Project, Maynooth University, https://github.com/PetriJF/FarmBot_ROS2
10. Pilz GmbH & Co. KG, "Pilz Industrial Motion Planner," MoveIt 2 Documentation, https://moveit.picknik.ai
11. Open Robotics, "URDF — Unified Robot Description Format," http://wiki.ros.org/urdf
12. M. Quigley et al., "ROS: an open-source Robot Operating System," *ICRA Workshop on Open Source Software*, 2009.
