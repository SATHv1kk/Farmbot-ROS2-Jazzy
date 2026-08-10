# Security Policy

## Scope

This repository is a ROS 2 / Gazebo simulation workspace for an academic and hobbyist robotics
project. It is **not production software** — there is no real robot, no network-exposed
service, and no handling of sensitive data. Security here is mostly about safe defaults for
simulation and (eventually) hardware bring-up, not about defending a running service.

## Known characteristics worth knowing about

| | Characteristic |
|---|---|
| 🐳 | **The Docker image runs with broad host access.** `docker-compose.yml` mounts `/dev/dri` (GPU render device) and X11 sockets for RViz/Gazebo GUI forwarding. Only run the provided container config on a host you trust. |
| 🌐 | **No network-facing service.** ROS 2/Gazebo communicate over local DDS on your machine; nothing here is designed to be exposed to an untrusted network. If you bridge this workspace to a real robot or a public network, that's on you to secure. |
| 🧩 | **Third-party build dependencies.** `rosdep install` and the apt package list in the Dockerfile pull packages from upstream ROS/Ubuntu repositories at build time — the usual supply-chain trust boundary of any ROS workspace. |
| 🤖 | **This is simulation-only today.** There is no hardware-in-the-loop path yet (see `docs/DESIGN.md` §14). If that changes, the security surface changes with it — actuator commands driving a real gantry would need real safety review, not just this document. |

## Reporting a vulnerability

If you find a security issue in this code, please open an issue describing it. This is an
educational/research repository with a single maintainer — there's no formal disclosure SLA, but
I'll look at it.

## Supported versions

There are no tagged releases yet; only the current state of `main` is maintained.

This code is provided for **educational and research purposes**, without warranty, under the
[Apache License 2.0](LICENSE).
