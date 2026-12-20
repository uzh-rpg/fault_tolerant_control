---
venue: RAL
year: 2021
repo: uzh-rpg__fault_tolerant_control
url: https://github.com/uzh-rpg/fault_tolerant_control
commit: a626b6d
paper: "Autonomous Quadrotor Flight Despite Rotor Failure With Onboard Vision Sensors: Frames vs. Events"
languages: C++, Python
ros: ROS 1 Melodic
upstream_docker: none
replication_files: Dockerfile, docker/ftc_sim_headless.launch, docker/ftc_demo.py, docker/run_demo.bash
base_image: ros:melodic-ros-base-bionic
gpu_required: "no"
data: none (RotorS/Gazebo 9 simulation; the README's VIO test bag is offline, Seafile 404)
demo: Headless RotorS hummingbird flight with the repo's fault-tolerant controller; rotor 3 switched off, 15 s three-rotor hover, then nine setpoints in a 2 m square at 5 s steps
run_command: docker build --progress=plain -t osrr/uzh-rpg__fault_tolerant_control:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=31 osrr/uzh-rpg__fault_tolerant_control:demo
result: partial
result_detail: "3 identical runs: after rotor 3 off the drone stays airborne (min z 1.00 m), spins at 13.3 rad/s, 3-rotor hover RMSE 0.043-0.044 m, 9-setpoint square RMSE 0.18 m (settled) / 0.43 m (all); PASS. Simulation with ground-truth state only; VIO not run (bag 404), real-flight Table I not comparable"
fixes: snapshots.ros.org apt source (403) replaced by packages.ros.org; dependencies.yaml ssh URLs replaced by https and pinned to Jan 2021 (rotors_simulator 7f6b552, mav_comm 46e4d40, eigen_catkin 3323b38, catkin_simple 0e62848); rotors_joy_interface/rotors_hil_interface ignored; headless launch without gzclient, joy_node, hovering_example; demo script publishes one joystick button 3 message (harmless, not needed: use_vio_ is set in the constructor); wait for /use_sim_time before starting the script
image_size: 2.65 GB
build_minutes: 5
work_minutes: 50
date: "2026-12-20"
---

## Summary

The repository holds the fault-tolerant flight controller (`ftc_ctrl`, nonlinear dynamic inversion with the primary-axis approach), a RotorS bridge (`rotors_interface`), the rotation-corrected complementary filter (`ftc_state_est`) and a frame-based VIO (`vio_estimator`) of Sun et al., RA-L 2021. All results in the paper are real flights with motion capture ground truth (Figs. 7–8, Table I); the event-based estimator was not released, and the bag offered for testing the frame-based VIO is gone (Seafile link returns 404). What can be run is the README's second test: the controller in the RotorS/Gazebo simulator. I built it on ROS Melodic with Gazebo 9 and RotorS from January 2021, made the README's interactive Gazebo + joystick session headless and scripted, and ran it three times: after rotor 3 is switched off, the quadrotor spins about its primary axis at 13.3 rad/s, holds a 1 m hover with 0.04 m position RMSE, and flies the nine-setpoint square. The result is `partial`: the controller works in simulation, but on ground-truth state, not on the paper's vision-based estimates and hardware, so no number in the paper can be compared.

## Repository

- C++ catkin packages (catkin_simple), ~820 lines in `ftc_ctrl` + `rotors_interface`; `vio_estimator` is a large ZE/OKVIS-style codebase needing ~16 ethz-asl catkin dependencies (`dependencies.yaml`, ssh URLs).
- Simulation entry: `ftc_ctrl/launch/testSim.launch` (Gazebo GUI, `hovering_example`, `joy_node`), scripts `ftc_ctrl/scripts/start_rotors.sh`, `stop_rotor.sh`, `reference.sh`.
- Parameters: `ftc_ctrl/parameters/simulation.yaml` (`failed_prop: 3`, 100 Hz control, notch filter on).
- In simulation `rotors_interface` forwards RotorS `ground_truth/odometry` as `state_est` (`rotors_interface.cpp:38-80`), so no estimator is in the loop.
- No Dockerfile upstream. Triage: no deep-learning code.

## Steps

1. Paper text extracted (`pdftotext`, from rpg.ifi.uzh.ch/docs/RAL21_Sun.pdf). Paper targets: Fig. 8 (nine setpoints in a square, 5 s steps, real flight with VIO), Table I (hover position RMSE in real flight: frames 0.50 m at 500 lux, events 0.48 m). No simulation results are reported.
2. Data check: the README bag `https://seafile.ifi.uzh.ch/d/44ac95d256124af287a3/` returns HTTP 404; a web search found no other copy. `ftc_state_est/launch/testCF.launch` needs `/home/sihao/data/VIO_result_2020-10-06-11-59-02.bag`, not released. So neither the VIO nor the complementary filter can be run on data. Decided not to build `vio_estimator` (nothing to run it on).
3. Target chosen: the README's RotorS simulation of the controller. **Pass criterion, fixed before the first run** (constants in `docker/ftc_demo.py`): after the rotor is switched off the vehicle stays above 0.30 m for the rest of the run; position RMSE in the 15 s three-rotor hover window (starting 10 s after the failure) ≤ 0.50 m (Table I's best real-flight value); mean |yaw rate| in that window ≥ 5 rad/s (the failure mode must actually spin the vehicle). Square tracking is reported, not judged (the paper gives no number for it).
4. Code reading: in `ftc_ctrl.cpp:353-384`, horizontal acceleration is computed from the position error only when `use_vio_` is set, and joystick button 3 can set it (`ftc_ctrl.cpp:158-165`). [Correction: the constructor already sets `use_vio_ = true` unconditionally at `ftc_ctrl.cpp:77`, overriding the header default `false` (`ftc_ctrl.h:124`), so position control is on from the start and the README's script flow does hold x/y; the joystick message below is harmless but not needed.] The demo publishes one `sensor_msgs/Joy` on `hummingbird/joy` with only button 3 pressed (all axes 0, no manual/kill/failure button), the same action as the pilot in the real experiment.
5. Dockerfile (`ros:melodic-ros-base-bionic`): first build failed at `apt-get update`: `Err:5 http://snapshots.ros.org/melodic/final/ubuntu bionic InRelease 403 Forbidden`. Removed `ros1-snapshots.list`, added packages.ros.org with the current `ros.key`. Dependencies cloned over https at commits from before Feb 2021; `rotors_joy_interface`, `rotors_hil_interface` and the `rotors_simulator` metapackage ignored. Only `quad_msgs`, `ftc_ctrl`, `rotors_interface`, `ftc_state_est` copied into the workspace. `catkin build -j3 -p3`: 18 packages, 1 min 11 s, 3 with warnings. Containers run with `--cpus=3`; non-root user `ftc` runs the demo.
6. `docker/ftc_sim_headless.launch`: testSim.launch with `gui:=false headless:=true paused:=false`, without `joy_node` and `hovering_example` (the latter only unpauses physics and sends a trajectory that no node in this launch consumes).
7. Run 1: metrics wrong (`rotor switched off at t=1797760285.48 s`, `min z nan`): the script had started before roslaunch set `/use_sim_time`, so rospy used wall time while the odometry has sim time. Fix: `run_demo.bash` waits (max 120 s) for `/use_sim_time` = true before starting the script. The criterion was not changed.
8. Runs 2, 3 and 4 (run 4 after only changing the log excerpt pattern in `run_demo.bash`): PASS, numbers identical to 3 decimals (below).
9. Observation, not judged: before take-off the ground-truth odometry x/y jumps by several metres per sample while z stays at 0.059 m (`ftc_flight.csv` rows at t = 0.28–3.08 s), and the vehicle leaves the ground with y ≈ 0.74 m that decays only slowly in four-rotor mode (0.354 m RMSE in the four-rotor hover window). Is the odometry noise a RotorS ground-contact effect, and does it wind up the position integrator at arming? Not confirmed.

## Result

Run 2 (from the run logs; runs 3 and 4 identical to ±0.001 m):

```
[INFO] [1797760401.226301, 18.180000]: [demo] rotor switched off at t=18.18 s
[demo] samples: 9291 odometry messages, 92.9 s sim time
[demo] hover, 4 rotors:  position RMSE 0.354 m (xy 0.354 m) over 500 samples
[demo] hover, 3 rotors:  position RMSE 0.044 m (xy 0.044 m) over 1500 samples, mean |yaw rate| 13.3 rad/s
[demo] 9-setpoint square: RMSE to active setpoint 0.430 m (all), 0.183 m (last 2 s of each step)
[demo] final position (-0.02, -0.12, 1.00) m, setpoint (0, 0, 1.0)
[demo] after failure: min z 1.00 m, max z 1.02 m
[demo] criteria: airborne after failure (min z > 0.30 m): True; 3-rotor hover RMSE <= 0.50 m: True; mean |yaw rate| >= 5.0 rad/s: True
[demo] RESULT: PASS
```

| Quantity | Paper (real flight, VIO) | This replication (RotorS, ground truth) |
| --- | --- | --- |
| Hover position RMSE after rotor loss | 0.50 m frames / 0.48 m events at 500 lux (Table I) | 0.043–0.044 m (3 runs) |
| Yaw rate after failure | "over 20 rad/s" (abstract, Sec. VI-B) | 13.3 rad/s (hummingbird model) |
| Nine-setpoint square, 5 s steps | Fig. 8, no RMSE given | 0.18 m (last 2 s of each step), 0.43 m (all samples) |

The numbers are not comparable: the paper's errors include VIO error on a real vehicle; here the controller gets perfect state from the simulator. Simulation ran close to real time on 3 CPUs (92.9 s simulated in ~95 s).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/uzh-rpg__fault_tolerant_control.git
cd uzh-rpg__fault_tolerant_control
docker build --progress=plain -t osrr/uzh-rpg__fault_tolerant_control:demo .
docker run --rm --cpus=3 -e ROS_DOMAIN_ID=31 osrr/uzh-rpg__fault_tolerant_control:demo
# keep the trajectory CSV:
docker run --rm --cpus=3 -e FTC_OUTPUT_DIR=/out -v <out>:/out osrr/uzh-rpg__fault_tolerant_control:demo
```

(On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`.) The demo takes about 2 minutes and needs no GPU or data.

## Limitations / notes

- The vision part of the paper (frame-based VIO, event-based VIO, the rotation-corrected complementary filter on real data) was not run: the event VIO was never released, and the bags for the frame VIO and the filter are not online. `vio_estimator` was not built.
- The state fed to the controller is RotorS ground truth (`rotors_interface`), as in the repo's simulation; the RotorS hummingbird is not the authors' vehicle, although `simulation.yaml` is the authors' file for it.
- The demo publishes a joystick button 3 message (`use_vio_`). This is not needed: the constructor sets `use_vio_ = true` at `ftc_ctrl.cpp:77`.
- `hovering_example` and `joy_node` from testSim.launch are omitted; the interactive scripts are replaced by `docker/ftc_demo.py` (take-off to 1 m at (0, 0), 5 s four-rotor hover, rotor 3 off, 10 s transient, 15 s hover, square (0,0)→(2,0)→(2,2)→(0,2)→(0,0) through 9 setpoints, 5 s final hover).
- The run is deterministic here (three runs agree to 0.001 m).
- Build: at most 3 jobs (`catkin build -j3 -p3`), all containers `--cpus=3`, CPU only (`NVIDIA_VISIBLE_DEVICES=void`). The run logs and the trajectory CSV (`ftc_flight.csv`) were kept locally.

## Reviewer note (2026-12-20)
- **Checks:**
  - In the run logs, the first run prints FAIL. It ran on wall time before `/use_sim_time` was set, so its metrics were nan. The fix was to the timing; the criterion was not changed.
  - The other three runs print `[demo] RESULT: PASS`.
  - The README rosbag link is a Seafile folder, and dependencies.yaml uses ssh URLs. Both confirmed.
- **Correction:** an earlier version of this log said the joystick message was needed for position control. It is not: `use_vio_` is set to true in the NDICtrl constructor (`ftc_ctrl.cpp:77`), so horizontal position control is on without any joystick message. Step 4 and the notes above were corrected in place.
- **Partial is right:** this is simulation with RotorS ground truth and the hummingbird model. The VIO and the complementary filter were not run (bag 404), and no number from the paper's real-flight Table I is comparable.
