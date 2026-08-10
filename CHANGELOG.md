# Changelog

All notable changes to this project are documented here.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

This project doesn't have tagged releases yet — it's under active development, and the "Verified
working" / "Roadmap" split in the README is the more accurate day-to-day source of truth than
this file. This changelog will start tracking version-tagged releases once the first one ships.

## [Unreleased]

### Added

- CAD → URDF pipeline consolidating the manufacturer's 1,174-part Onshape export into a 5-link /
  3-DOF kinematic model, driven by real Onshape subassembly data rather than keyword guessing
- Full `ros2_control` + Gazebo Sim (Harmonic) physics integration for the X/Y/Z prismatic gantry
- RViz visualization with full CAD mesh detail (`display.launch.py`)
- Keyboard teleoperation with joint-limit clamping
- MoveIt 2 configuration (SRDF, KDL kinematics, OMPL + Pilz pipelines) and a planner benchmark
  across all 23 OMPL planners
- Camera-based plant/vegetation detector (HSV threshold baseline)
- Docker/docker-compose build for a reproducible environment
- 76 automated tests (CAD-part classifier, X/Y/Z home-anchor kinematics, Gazebo world-anchor fix)
  plus the standard `ament` lint set, gated in CI

### Known issues

- `z_axis_joint` oscillates and does not settle under live-physics teleop position control — see
  README "Known issue" and `docs/DESIGN.md` §14 item 11
- MoveIt 2 trajectory-mode execution against live physics has three documented, unresolved issues
  — see `docs/DESIGN.md` §14 item 12
- Several features (Docker build re-verification, MoveIt mock-hardware demo, Pilz execution,
  planner/coverage scripts, CI green-on-fresh-push, RViz `viewer_only` full-mesh mode) exist in
  the codebase but haven't been re-confirmed working on a live run recently — see the README's
  Roadmap section for the current list
