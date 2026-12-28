---
venue: IROS
year: 2024
repo: Yue-0__SF-Tracker
url: https://github.com/Yue-0/SF-Tracker
commit: 2f4d732
paper: "Safety-First Tracker: A Trajectory Planning Framework for Omnidirectional Robot Tracking"
languages: C++, Python
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/run_demo.py, docker/arena.py, docker/demo.launch, docker/fig5c_target.csv, docker/timing.patch, docker/fixes.patch, docker/units.patch
base_image: osrf/ros:noetic-desktop-full
gpu_required: "no"
data: bundled (Gazebo world and robot of the paper); target path digitised from Fig. 5(c)
demo: headless Gazebo, upstream planner and controller follow the target along the path of Fig. 5(c) for 5 trials; computes Table II (dangerous share, distance, yaw error) and compares with the paper
run_command: docker build -t osrr/yue-0__sf-tracker:demo . && docker run --rm --cpus=2 --memory=24g -e NVIDIA_VISIBLE_DEVICES=void osrr/yue-0__sf-tracker:demo
result: partial
result_detail: "Criterion FAIL. Target at constant 1.5 m/s, first 5 trials: dangerous 14.9 % (paper 2.88 %), distance 0.518 +- 0.111 m (0.57 +- 0.15), yaw error 0.233 pi (0.04 pi), no collision, but the robot falls 2.5 m behind and cuts the course. If the target waits for the robot, the tracker drives the paper's Fig. 5(c) path (mean deviation 0.07-0.08 m) with 18.3 % dangerous, 0.10 pi. The planner crashed in 5 of 20 trials of the released code"
fixes: "Eigen include directory missing in sf_tracker/CMakeLists.txt (CPATH); RViz and mouse input replaced by a script; Xvfb + Mesa for the gpu_ray lidar; snapshots.ros.org removed; optional docker/fixes.patch (FIXED=1, not in the default run): ESDF gradient x 100, visibility gradient / 6, index out of bounds, division by zero in the acceleration estimate"
image_size: 4.6 GB
build_minutes: 1
work_minutes: 75
date: "2026-12-28"
---

## Summary

SF-Tracker plans a safe path and then the orientation of an omnidirectional robot that follows a moving target. The
repository has the planner, the controller and the Gazebo world of the paper, so the simulation of Section V-B could be run
headless on CPU. The paper does not give the target's motion as data; it was digitised from Fig. 5(c).

- With the target at a constant 1.5 m/s, the criterion written before the first run **fails**. The robot never collided in
  the first five trials, but it falls about 2.5 m behind, does not go round the upper part of the course, spends 14.9 % of the time closer than
  0.4 m to an obstacle (paper 2.88 %) and has a yaw error of 0.233 pi (paper 0.04 pi).
- In a second protocol, chosen after that failure, the target waits when the robot is more than 1.5 m away. The robot then
  drives almost exactly the path of Fig. 5(c) (mean deviation 0.07-0.08 m) and always sees the target, but the dangerous
  share (18.3 %) and the yaw error (0.10 pi) are still well above the paper.
- The released planner has two gradients that do not match their cost functions (checked numerically), one read past the end
  of an array and a division by zero that kills the planner in simulation. With these four points corrected, the dangerous
  share drops to 4.7 % (constant speed) and 10.3 % (waiting target), and 10 of 10 trials finish.

The result is `partial`: the method runs in the paper's world and follows the target, but two of the three metrics of
Table II are clearly worse than in the paper.

## Repository

- `src/sf_tracker`: `costmap` (grid and ESDF from the lidar, 10 Hz), `planner` (A*, key-point graph, Dijkstra, two B-spline
  optimisations with LBFGS-Lite, every 0.1 s), `control` (50 Hz `/cmd_vel`).
- `src/simulator`: the 8 m x 4.5 m world of Fig. 5, the robot (0.4 m x 0.4 m; the paper says 0.5 m x 0.5 m), and a `target`
  node that moves at 1.5 m/s to the last `/initialpose`.
- `src/real_world`: lidar and camera side of the real robot; needs the hardware, not used.
- No Dockerfile, one branch, three issues. Issue #3 ("no response when given the target point"): the user must use
  "2D Pose Estimate", not "2D Nav Goal"; the target node indeed only subscribes to `/initialpose` (`target.cpp:36-44`).

## Steps

1. Took the paper from the link that the first author gives in issue #2, read Tables I-III also in the page image. The
   parameters of `planning.launch` are those of Table I.
2. Digitised the red (target, 18.7 m) and blue (tracker, 16.1 m) curves of Fig. 5(c); the scale comes from the 1 m grid.
3. Wrote the evaluator (`docker/arena.py`) and checked it on the authors' own curves before any run: the blue curve gives
   0.592 +- 0.169 m and 1.5 % under 0.4 m; the green curve of Fig. 6 gives 0.571 +- 0.156 m (Table II: 0.57 +- 0.15 m, 2.88 %).
4. Wrote the criterion before the first run (5 trials): C1 centre distance > 0.25 m always; C2 dangerous share <= 5.76 %
   (2 x paper); C3 distance 0.57 +- 0.06 m and std 0.15 +- 0.05 m; C4 yaw error <= 0.06 pi; C5 robot within 1.0 m of the
   target at some time in the 5 s after it stops. It was not changed afterwards.
5. First build failed: `lbfgs:6:10: fatal error: Eigen/Eigen: No such file or directory`. `sf_tracker/CMakeLists.txt` calls
   `find_package(Eigen3)` but never adds the include directory. Fix: `CPATH=/usr/include/eigen3` in the image.
6. The first container hung because `xvfb-run` was process 1 (my script); it is now a child of bash.
7. One trial, then five: FAIL (below). To see if computing time was the cause, ran Gazebo at a quarter of real time
   (`SPEED=0.25`): the same lag and 21 % dangerous, so a slow host does not explain the difference.
8. One trial of the first five was counted although the planner had died in it (trial 3). Later versions of the demo stop such
   a trial and count it as not finished.
9. Fig. 6 has about 282 samples. If they were taken at the 10 Hz of the planner, the authors' run lasted about 28 s, not the
   12.5 s that the path takes at 1.5 m/s. Did the target, moved by hand, stop at times? The paper does not say. This led to
   the second protocol (`LEAD=1.5`), written down before its first run and reported apart.
10. The planner's optimisers looked too fast (0.31 ms and 0.09 ms), so their gradients were compared with finite differences:
    see "Findings". Wrote `docker/fixes.patch` and repeated both protocols with it.
11. Looked for the crash with an instrumented copy (message when the acceleration is not finite, `libSegFault`).

## Result

Table II of the paper and the runs here. Window: first target motion until the target stops; one sample per `/odom` message
(60 Hz simulated); values are means over the finished trials. Real-time factor 0.83-0.99 (0.25 where stated).

| Run | Trials finished | Dangerous (< 0.4 m) | Distance (m) | Min (m) | Yaw error | Line of sight | Robot path |
|---|---|---|---|---|---|---|---|
| Paper, SF-Tracker (Table II) | 1 shown | 2.88 % | 0.57 +- 0.15 | ~0.4 (Fig. 6) | 0.04 pi | "maintained" | 16.1 m (Fig. 5c) |
| Paper, Vis-Planner / Elastic Tracker | | 12.36 % / 28.57 % | 0.58 +- 0.17 / 0.51 +- 0.23 | 0.25 | 0.06 pi / 0.01 pi | | |
| **Released, constant 1.5 m/s** (criterion) | 5/5 (planner died in one) | 14.9 % (8.5-22.4) | 0.518 +- 0.111 | 0.311 | 0.233 pi | 70-76 % | 5.9-6.6 m |
| Released, same, final image | 3/5 | 19.2 % | 0.502 +- 0.107 | 0.323 | 0.250 pi | 75-78 % | 5.7-6.8 m |
| Released, simulation at 0.25 x | 2/2 | 21.2 % | 0.523 +- 0.132 | 0.202 | 0.150 pi | 79 % | 7.6-8.1 m |
| Released, target waits (post hoc) | 4/5 | 18.3 % | 0.536 +- 0.178 | 0.305 | 0.103 pi | 100 % | 15.2-15.4 m |
| `FIXED=1`, constant 1.5 m/s | 5/5 | 4.7 % | 0.541 +- 0.113 | 0.368 | 0.154 pi | 78-79 % | 5.3-5.6 m |
| `FIXED=1`, target waits (post hoc) | 5/5 | 10.3 % | 0.543 +- 0.172 | 0.311 | 0.110 pi | 100 % | 15.4-15.8 m |
| No safety term, constant 1.5 m/s | 4/5 | 61.7 % | 0.362 +- 0.173 | 0.200 (contact) | 0.078 pi | 39-67 % | |

Also run with the released code: one first trial (6.4 %, 0.521 +- 0.094 m, 0.228 pi) and two trials with timing messages
(15.6 %, 0.520 m, 0.231 pi; the other one crashed). Without the safety term and with a waiting target: 34.5 % in one trial, the
second one crashed and the run was stopped.

Every protocol fails the criterion. The constant-speed runs meet C1 at normal speed (one of the two trials at 0.25 x touched
an obstacle, 0.202 m); with `FIXED=1` they also meet C2 and C3. C4 and C5 are never met: the robot stops about 1.1 m from the resting
target; in the trial checked in detail (the first one) it then creeps at about 0.01 m/s (planned distance: 0.5 m). Is this because every new plan starts from the last, almost zero,
velocity command? Not confirmed.

What agrees with the paper: no collision at normal speed, the tracker drives the route of Fig. 5(c) when the target waits, and
without the trajectory optimisation's safety term the robot hits obstacles (Fig. 7).

Computing times (Table III), at 0.25 x real time, shared host, 2 CPUs, so only indicative:

| Step | Here (ms) | Paper (ms) |
|---|---|---|
| Path search | 9.62 +- 4.49 | 1.33 +- 0.36 |
| ESDF construction | 11.65 +- 4.02 | 0.82 +- 0.15 |
| Trajectory optimisation | 0.31 +- 0.78 | 2.49 +- 1.39 |
| Orientation optimisation | 0.09 +- 0.16 | 1.23 +- 0.74 |
| Search + both optimisations | 10.02 +- 4.62 | pipeline 5.07 +- 1.75 |

The released map has 2000 x 2000 cells (20 m at 1 cm). Was a smaller map used for Table III? The paper does not say.

### Findings in the released code

1. `planner.cpp:127-138`, safety gradient: the ESDF differences are per cell, but the variables are in metres, so the gradient
   lacks `1 / scale`. Finite differences are 100.0 times the analytic value. The optimiser stops early ("line search reaches
   the maximum try number") and moves the test path by at most 0.04 m; corrected, 0.41 m (cost 148 -> 133, corrected 148 -> 39).
2. `planner.cpp:230-238`, visibility gradient: lacks the `1 / 6` of the B-spline position (ratio 0.167). The other four
   gradients agree with finite differences.
3. `planner.cpp:232`, `a[i]`: control points i-1, i, i+1 give trajectory point i-1, so the target angle is one step off and the last
   one is read past the end of the array (AddressSanitizer: heap-buffer-overflow, 0 bytes after an 80-byte region).
4. `planner.cpp:372`, acceleration estimate `1.0 / (now - time)`: in simulation two `/cmd_vel` messages can arrive at the same
   simulated time, the acceleration becomes infinite or NaN, and the planner crashes (exit code -11); often gzserver then aborts too.
   In the instrumented runs the last non-finite acceleration came just before each of the 6 crashes in 8 trials. Without
   the instrumentation 5 of 20 trials of the released code crashed (4 of the 20 used the copy with timing messages); with the correction 0 of 10. With a wall clock (real robot) the two times
   practically never coincide, so the real robot should not be affected.

Output of the default run (final image; the image exits with code 1):

```
[demo] trial 1 did not finish; processes that died (exit code): [('planner', '-11')]
[demo] trial 2: dangerous 10.72 %, distance 0.529 +- 0.100 m (min 0.323, body 0.047), yaw error 0.240 pi, line of sight 75.2 %, gap 2.47 m (end 1.18), 12.2 s, 8.6 plans/s, real-time factor 0.96
[demo] trial 3: dangerous 29.57 %, distance 0.472 +- 0.115 m (min 0.338, body 0.054), yaw error 0.232 pi, line of sight 77.8 %, gap 2.60 m (end 1.08), 12.2 s, 8.1 plans/s, real-time factor 0.99
[demo] trial 4: dangerous 17.41 %, distance 0.505 +- 0.107 m (min 0.323, body 0.031), yaw error 0.276 pi, line of sight 77.4 %, gap 2.52 m (end 0.99), 12.2 s, 8.4 plans/s, real-time factor 0.95
[demo] trial 5 did not finish; processes that died (exit code): [('planner', '-11'), ('gazebo', '134')]
[demo] C1 no collision (centre > 0.25 m)                ok
[demo] C2 dangerous <= 5.76 %                           NOT MET
[demo] C3 distance 0.57 +- 0.06 m, std 0.15 +- 0.05 m   NOT MET
[demo] C4 yaw error <= 0.06 pi                          NOT MET
[demo] C5 target reached (<= 1.0 m)                     NOT MET
[demo] RESULT: FAIL
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/Yue-0__SF-Tracker.git
cd Yue-0__SF-Tracker
docker build -t osrr/yue-0__sf-tracker:demo .
docker run --rm --cpus=2 --memory=24g osrr/yue-0__sf-tracker:demo                        # 5 trials, about 4 min
docker run --rm --cpus=2 --memory=24g -e LEAD=1.5 osrr/yue-0__sf-tracker:demo            # the target waits
docker run --rm --cpus=2 --memory=24g -e FIXED=1 osrr/yue-0__sf-tracker:demo             # with docker/fixes.patch
docker run --rm --cpus=2 --memory=24g -e LAMBDA_SAFETY=0 osrr/yue-0__sf-tracker:demo     # without the safety term
docker run --rm --cpus=2 --memory=24g -e TIMING=1 -e SPEED=0.25 osrr/yue-0__sf-tracker:demo   # Table III
```

Add `-e NVIDIA_VISIBLE_DEVICES=void` on a host whose default runtime is nvidia. To keep the recordings (bag, CSV, JSON and
launch log per trial), add `-v <out>:/out -e SF_OUT=/out`, with `<out>` writable for uid 1000.

## Limitations / notes

- The target path is a digitised figure; the authors' timing along it is unknown and matters much (see step 9). The paper
  shows one run and does not say how many it averages.
- The robot first turns towards +y before the target starts, as in the upstream launch file, where the target begins 0.1 m
  from the robot in that direction. In Fig. 5(c) the target begins 1.6 m from the robot.
- Vis-Planner and Elastic Tracker are not in the repository and were not run. The A*-only ablation needs code changes and was not
  run. "No safety term" (`lambda_safety = 0`) is close to, not the same as, the paper's "w/o trajectory optimization".
- The four corrections were tested together, not one by one.
- Containers ran with 2 CPUs and 24 GB, builds with `-j2`; the host was shared (load 9-11 on 16 threads). The lidar is rendered by Mesa on the CPU.
- The metrics were computed twice, by the demo and by a separate script with its own geometry code, with equal results.
- No neural network was trained or run; the visual tracker (HiT, ONNX) belongs to the real robot.

## Reviewer note (2026-12-28)

- Dangerous share, distance, minimum, yaw error and gap were recomputed with separate code from the recorded poses and the boxes of `map.world`, for all 11 run groups with finished trials that were kept: same values as in the table. The planner died in 1 of the first 5 trials, 2 of 5 with the final image, 6 of 8 instrumented ones and 0 of 10 with the corrections.
- The criterion file (09:51) is older than the first trial (09:57) and was not changed.
- The four findings were read again in the source and hold. The square root of the distance in the safety term is not a fault: the limit is loaded as `sqrt(safe_distance)` (`planner.cpp:286`), and the paper describes this penalty (Fig. 4).
- The corrections were tested together, so their separate effects are not known. They bring the result closer to the paper but do not reproduce it, and the unknown motion of the target remains a possible cause of the difference.

## Test of this branch (2026-12-28)

Changes to the Docker files after the replication: the demo prints the measured values next to Table II, then the same limits as
before with "met" or "not met", and a neutral last line. Its exit code is 0 if at least one trial could be evaluated (`STRICT=1`: 1
if a limit is not met). A trial in which the planner dies, or that runs below 0.8 of real time, is not evaluated, and this is
printed. `docker/units.patch` (`FIXED=2`) is new. The output shown above under "Result" is from the earlier version.

**Correction.** Section V-B of the paper does describe the target: a human moves it with a keyboard, at 1.5 m/s. Not described
are the path as data and whether the target stopped on the way.

**Two more points in the released code** (`src/sf_tracker/include/sf_tracker/trajectory.hpp`), found while looking for
conventions under which the gradients would be right:

5. `plan` gives `bspline::creat2d` the path points in cells, but the start velocity and acceleration in m/s and m/s^2. With a scale
   of 0.01 m, a robot that moves at 1 m/s gets a new plan that starts at 0.016 m/s (0.006 m/s for a robot at rest).
6. `optimize` returns early for 6 or fewer control points, before the conversion from cells to metres. This concerns paths shorter
   than 0.75 m, that is, a target nearer than about 1.25 m. In the recordings of the replication these plans have
   coordinates near 1000. The controller then stretches the time, and the robot creeps at about 0.01 m/s: this explains the
   slow end of the runs that is described under "Result".

**The changes one by one.** The plan was written before the first run: released code and eight variants, target at constant 1.5 m/s,
trials in turn, until each variant had 5 trials with the planner alive and a real-time factor of at least 0.8 (all evaluated
trials had 0.85 to 1.00). Mean over 5 trials, range in brackets:

| Variant | Planner died | Dangerous (%) | Distance (m) | Smallest distance, mean of trials (m) | Yaw error (pi) | Mean gap to target (m) | Robot path (m) |
|---|---|---|---|---|---|---|---|
| Paper | | 2.88 | 0.57 +- 0.15 | ~0.4 | 0.04 | | 16.1 |
| R: released code | 3 of 8 | 8.2 [5.6, 12.1] | 0.545 +- 0.112 | 0.332 [0.309, 0.357] | 0.219 [0.206, 0.235] | 2.50 [2.40, 2.59] | 6.5 [6.1, 7.1] |
| S: safety gradient x 1/scale | 3 of 8 | 0.6 [0.0, 2.8] | 0.519 +- 0.110 | 0.402 [0.389, 0.409] | 0.137 [0.113, 0.157] | 3.00 [2.95, 3.03] | 5.2 [5.0, 5.4] |
| V: visibility gradient x 1/6 | 1 of 6 | 15.2 [11.8, 18.2] | 0.506 +- 0.108 | 0.315 [0.252, 0.340] | 0.260 [0.232, 0.281] | 2.52 [2.50, 2.55] | 6.6 [6.2, 7.4] |
| I: `a[i - 1]` | 3 of 8 | 13.5 [8.1, 20.1] | 0.560 +- 0.123 | 0.318 [0.277, 0.359] | 0.192 [0.137, 0.217] | 2.54 [2.52, 2.57] | 6.5 [5.9, 7.0] |
| T: clock check | 0 of 5 | 12.2 [5.2, 16.4] | 0.523 +- 0.109 | 0.306 [0.280, 0.337] | 0.243 [0.212, 0.279] | 2.52 [2.43, 2.60] | 6.4 [5.8, 6.8] |
| S+V+I+T (`FIXED=1`) | 0 of 5 | 2.4 [0.0, 6.3] | 0.511 +- 0.109 | 0.393 [0.376, 0.406] | 0.129 [0.103, 0.148] | 3.03 [2.92, 3.13] | 5.2 [4.8, 5.3] |
| U: start velocity and acceleration in cells | 1 of 6 | 29.9 [16.9, 34.8] | 0.518 +- 0.174 | 0.219 [0.200, 0.240] | 0.240 [0.201, 0.308] | 1.78 [1.65, 1.89] | 16.0 [13.7, 18.7] |
| P: short plans in metres | 0 of 5 | 13.9 [10.4, 19.8] | 0.544 +- 0.115 | 0.333 [0.315, 0.346] | 0.219 [0.113, 0.264] | 2.54 [2.47, 2.66] | 6.6 [6.3, 6.9] |
| all six (`FIXED=2`) | 0 of 5 | 25.6 [12.5, 60.8] | 0.513 +- 0.199 | 0.226 [0.049, 0.349] | 0.184 [0.150, 0.234] | 1.84 [1.41, 2.64] | 15.3 [12.0, 16.5] |

- The safety gradient (S) alone gives the lower dangerous share of `FIXED=1`. The robot does not follow better: the
  path is shorter and the gap is larger.
- The start velocity (U) alone makes the robot drive the whole course, but nearer to the obstacles; the smallest distances are below 0.25 m.
- No clear effect was found for I and T on the metrics, and V only makes the mean distance a little smaller. "Clear" means here
  that all five values are outside the range of the five values of the released code. P only brings the robot nearer to the target at the end (0.93 m; released code 1.14 m).
- With all six changes the robot follows the course, but it is not safe: one trial had 60.8 % dangerous and a smallest
  distance of 0.049 m, and a second one came to 0.199 m. The weights of `planning.launch` were not tuned again.
- The planner died in 11 of 41 trials without change T and in 0 of 15 with it.
- With all six changes and the waiting target (`LEAD=1.5`, decided after these results): 5 of 5 trials, 17.1 % dangerous, 0.558 +- 0.181 m,
  smallest distance 0.284 m, yaw error 0.194 pi, path 17.5 m. This is not better than the released code (18.3 %, 0.103 pi).
- The limits C1 to C5 are not met together by any variant.

**Build.** In a clean `osrf/ros:noetic-desktop-full` image `catkin_make` stops because `Eigen/Eigen` is not found. With
`${EIGEN3_INCLUDE_DIRS}` in the `include_directories` of `sf_tracker/CMakeLists.txt`, all packages build, also `real_world`.

**Final test**, with an image built from a fresh clone of this branch (2 CPUs, no GPU):

- Default run: exit code 0, 4 of 5 trials evaluated, the planner died in one; the limits C2, C4 and C5 are not met.
- `FIXED=2`: 5 of 5 trials, 23.4 % dangerous, 0.531 +- 0.181 m, yaw error 0.163 pi, path 15.9 m; two trials came nearer than 0.25 m.
- `FIXED=1 TRIALS=1 STRICT=1`: exit code 1, as intended. This single trial had 19.2 % dangerous, much more than the
  0.0 to 6.7 % of the ten earlier trials with these changes, so the effect of the safety gradient is not the same in every trial.

```
[demo] SF-Tracker, 5 trials, lambda_safety 1e2, results in /out
[demo] trial 1 stopped: no /trajectory for 5 s (planner died?)
[demo] trial 1 did not finish and is not evaluated; processes that died (exit code): [('planner', '-11')]
[demo] trial 2: dangerous 9.89 %, distance 0.531 +- 0.094 m (min 0.333, body 0.041), yaw error 0.262 pi, line of sight 75.8 %, gap 2.45 m (end 1.18), path 7.0 m, 8.9 plans/s, real-time factor 0.92
[demo] trial 3: dangerous 17.90 %, distance 0.591 +- 0.155 m (min 0.325, body 0.067), yaw error 0.131 pi, line of sight 71.6 %, gap 2.64 m (end 1.17), path 6.7 m, 8.9 plans/s, real-time factor 0.92
[demo] trial 4: dangerous 15.04 %, distance 0.526 +- 0.111 m (min 0.299, body 0.023), yaw error 0.218 pi, line of sight 70.6 %, gap 2.53 m (end 0.99), path 7.4 m, 8.8 plans/s, real-time factor 0.95
[demo] trial 5: dangerous 7.11 %, distance 0.545 +- 0.103 m (min 0.350, body 0.060), yaw error 0.257 pi, line of sight 74.6 %, gap 2.42 m (end 1.20), path 7.1 m, 8.9 plans/s, real-time factor 0.94
[demo] mean of 4 trials          here     paper (Table II)
[demo] dangerous share (< 0.4 m)   12.486     2.88 %
[demo] distance                     0.548     0.57 m
[demo] distance, std                0.116     0.15 m
[demo] yaw error                    0.217     0.04 pi
[demo] robot path 7.1 m (Fig. 5(c): 16.1 m), mean distance to the target 2.51 m
[demo] limits of the replication (our choice, not the paper's):
[demo]   all trials finished                              not met
[demo]   C1 no collision (centre > 0.25 m)                met
[demo]   C2 dangerous <= 5.76 %                           not met
[demo]   C3 distance 0.57 +- 0.06 m, std 0.15 +- 0.05 m   met
[demo]   C4 yaw error <= 0.06 pi                          not met
[demo]   C5 target reached (<= 1.0 m)                     not met
[demo] DONE: 4 of 5 trials evaluated, planner crashed in 1
```
