---
venue: IROS
year: 2025
repo: 2lian__Motion-Stack
url: https://github.com/2lian/Motion-Stack
commit: e767aaf
paper: Robust and Modular Multi-Limb Synchronization in Motion Stack for Space Robots with Trajectory Clamping via Hypersphere
languages: Python
ros: ROS 2 Jazzy (RoboStack via pixi)
upstream_docker: none usable (isaac.docker/ needs licensed Isaac Sim, not used)
replication_files: docker/Dockerfile.demo, docker/demo/run_demo.bash, docker/demo/rate_limited_sim.py, docker/demo/sync_demo.py
base_image: ghcr.io/prefix-dev/pixi:0.59.0-noble
gpu_required: "no"
data: none (bundled moonbot_zero URDF, simulated joints)
demo: pytest suite + headless 4-limb moonbot_zero (lvl1+lvl2, simu mode) with a velocity-limited joint sim where leg 3 is 3x slower; JointSyncer unsafe/asap/lerp comparison of limb sync and tracking error, IkSyncer stance + 12-point circle
run_command: docker build -f docker/Dockerfile.demo -t osrr/2lian__motion-stack:demo . && docker run --rm --name osrr_motionstack -e ROS_DOMAIN_ID=119 osrr/2lian__motion-stack:demo
result: success
result_detail: "pytest 89 passed; slow-limb sim: lerp (hypersphere clamp) sync spread 0.098 and tracking err 0.087 rad (=interp. delta) vs unsafe spread 0.60 / err 0.80 rad and asap spread 0.58, same total time ~3.4 s; IK stance+circle all 4 legs, waypoint err 2.0 mm"
fixes: pixi install hit "No file descriptors available (os error 24)" -> raise ulimit -n to hard limit and --concurrent-downloads 8 in Dockerfile; mini_sim teleports position commands so sync is untestable -> added rate-limited joint sim with one slow leg
image_size: 4.26 GB
build_minutes: 4
work_minutes: 45
date: "2026-12-05"
---

## Summary

Motion Stack is a pure-Python ROS 2 stack for (multi-)limbed modular robots. The paper's contribution is
the multi-limb synchronisation in `JointSyncer`/`IkSyncer` (`src/motion_stack/motion_stack/api/`): each
trajectory step is clamped onto a hypersphere (inf-norm, radius `interpolation_delta`) centred on the
*measured* state of all joints of all limbs (`core/utils/hypersphere_clamp.py`), so if one limb lags,
the whole robot slows down and limbs stay synchronised. The pixi/RoboStack Jazzy environment builds from
the lock file in Docker; the upstream pytest suite passes (89 tests) and a headless simulation with one
deliberately slow limb shows the expected behaviour: `lerp` keeps all limbs within ~10% progress of each
other with command-vs-sensor error bounded by `interpolation_delta`, while `unsafe`/`asap` let the fast
limbs finish ~2 s ahead of the slow one.

## Repository

- `src/motion_stack`: core (lvl1 joint, lvl2 IK via roboticstoolbox, hypersphere clamp), API syncers,
  ROS 2 nodes, `LevelBuilder` launch builder; tests in `src/motion_stack/test/` (4 files).
- `src/motion_stack_tuto`: moonbot_zero URDF (4 legs x 3 revolute joints `joint<leg>_<i>`), tutorial
  high-level node; `src/ms_operator`: urwid TUI; `src/sim`: Isaac Sim bridge.
- Build: `pixi.toml` (envs humble/jazzy/kilted, tasks `build`, `test`), `pixi.lock`; legacy `dodo.py` (doit).
- CI: `.github/workflows/pixi_tests.yaml` (pixi build + pytest on humble/jazzy/kilted).
- No Dockerfile except `isaac.docker/` (Isaac Sim, licensed/heavy: not used).

## Steps

1. Read README, pixi.toml, CI workflow, launch builder, syncer and `mini_sim` code.
2. `docker/Dockerfile.demo` on `ghcr.io/prefix-dev/pixi:0.59.0-noble`: copy `pixi.toml`/`pixi.lock`,
   `pixi install -e jazzy --frozen`, then copy sources and `pixi run -e jazzy build` (same as CI).
   First build failed:
   `failed to open cache lock for writing ... No file descriptors available (os error 24)` (Docker build
   soft limit 1024 fds, pixi default 50 concurrent downloads). Fix: `ulimit -n "$(ulimit -Hn)"` and
   `--concurrent-downloads 8`. Second build OK (~3 min incl. downloads); colcon: 9 packages finished.
3. Demo design: upstream `mini_sim` sets position commands instantly, so synchronisation is never
   challenged. Added `docker/demo/rate_limited_sim.py` (serves `/joint_commands` -> `/joint_states` like
   mini_sim in `MS_simu_mode`, but moves joints at max 0.6 rad/s, leg 3 at 1/3 of that) and
   `docker/demo/sync_demo.py` (JointSyncerRos/IkSyncerRos API, same usage as the tutorial node) that moves
   all 12 joints 0 -> (0.6, 0.5, 0.8) rad -> 0 with `unsafe`, `asap` and `lerp`, logging sensor and
   command at 50 Hz, then runs IK stance + circle (lvl2) on all four legs.
   `docker/demo/run_demo.bash` runs pytest, launches `moonbot_zero.launch.py MS_simu_mode:=true` + sim +
   demo, and checks thresholds.
4. First run: everything worked but the cleanup `pkill -f motion_stack` killed the wrapping shell
   (exit 137) -> launch in its own session (`setsid`) and kill the process group. Per-limb 95% progress
   time was never reached by the slow limb before the future completed (on_target_delta 4 deg) -> use 90%.
5. Final run: PASS, ~65 s total.

## Result

```
89 passed, 9 warnings in 11.05s
[sync_demo] limb 1: joints ['joint1_1', 'joint1_2', 'joint1_3']   (... limbs 2-4)
[demo] summary (slow leg = 3, interpolation_delta = 0.087 rad)
[demo] mode    dir         dur[s]  sync_spread    max_track_err  t90 per limb [s]
[demo] unsafe  forward       3.70        0.599            0.800  {'1': 1.19, '2': 1.19, '3': 3.49, '4': 1.19}
[demo] unsafe  back          3.39        0.582            0.800  {'1': 1.18, '2': 1.18, '3': 3.2, '4': 1.18}
[demo] asap    forward       3.39        0.582            0.087  {'1': 1.18, '2': 1.18, '3': 3.2, '4': 1.18}
[demo] asap    back          3.39        0.582            0.087  {'1': 1.19, '2': 1.19, '3': 3.21, '4': 1.19}
[demo] lerp    forward       3.39        0.098            0.087  {'1': 2.98, '2': 2.98, '3': 3.22, '4': 2.98}
[demo] lerp    back          3.38        0.098            0.087  {'1': 2.98, '2': 2.98, '3': 3.22, '4': 2.98}
[demo] ik: {'stance_s': 8.35, 'circle_points': 13, 'circle_s': 15.54, 'max_ee_err_at_waypoints_mm': 2.0}
[demo] checks: lerp spread<=0.2, lerp track err<=2*delta, unsafe spread>=0.4, IK waypoint err<10mm -> OK
[demo] RESULT: PASS
```

Interpretation: `sync_spread` = max over time of (max - min) normalised progress across the 4 limbs.
With `lerp` (hypersphere clamping) the three fast limbs wait for the slow one (t90 2.98 s vs 3.22 s, spread
0.098, which is about one `interpolation_delta` of lag), and the command never leads the sensor by more
than `interpolation_delta` = 5 deg. `unsafe` sends the goal directly (error 0.8 rad, limbs desynchronised);
`asap` bounds the error per joint but does not synchronise limbs (spread 0.58). Total motion time is the same
(~3.4 s, set by the slow limb), i.e. synchronisation costs no time. IK syncer (lvl2) reaches every circle
waypoint on all four legs within the 2 mm on-target delta.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/2lian__Motion-Stack.git
cd 2lian__Motion-Stack
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/2lian__motion-stack:demo .
docker run --rm --name osrr_motionstack -e ROS_DOMAIN_ID=119 osrr/2lian__motion-stack:demo
# variants: -e SLOW_LEG=1 -e SLOW_FACTOR=0.2 -e INTERP_DELTA=0.05
# tests only: docker run --rm osrr/2lian__motion-stack:demo pixi run -e jazzy pytest ./src/motion_stack/test/
```

## Limitations / notes

- The rate-limited joint simulator and the metrics script are replication additions; upstream only ships
  `mini_sim` (instant position) + RViz, and Isaac Sim for physics (licensed, not used). Paper's
  hardware experiments (space robot limbs, network delays) are not reproduced; no quantitative paper
  numbers were compared.
- Only the Jazzy pixi environment was built (humble/kilted are in the same lock file).
- At teardown the launch log shows `lazy_joint_state_publisher ... process has died (exit 1)` and
  ExternalShutdownException tracebacks: caused by the SIGINT shutdown, not by the demo. At startup lvl1
  prints transient `NONE CORRESPOND to joints` errors until every leg's joints are present in /joint_states.
- No GPU needed.
