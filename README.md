# SAFMC recorded flight replay

Flights 39 and 40 came from two separate runs of Drone 8 in one room. We replay them as Drone 0 and Drone 1. Both receive peer scans for mapping. Only Drone 1 matches against Drone 0. This tests the mapping software with recorded sensor data and reliable simulated communication. It cannot measure simultaneous radio performance.

## What changed when we changed the heading?

We fixed the heading before each run and kept the same Vicon samples for scoring. Angles are counterclockwise from Vicon +X. The table gives horizontal position RMSE in centimetres. Lower is better.

| Assumption | Flight | Heading | Raw PX4 | Independent SLAM | Collaborative SLAM |
|---|---:|---:|---:|---:|---:|
| zero | 39 | 0.0 | 36.773 | 28.857 | 28.857 |
| zero | 40 | 0.0 | 81.593 | 61.124 | 25.701 |
| wall | 39 | 0.0 | 36.773 | 28.857 | 28.857 |
| wall | 40 | 2.5 | 56.485 | 35.284 | 24.888 |
| fitted | 39 | 3.68 | 43.794 | 62.636 | 62.636 |
| fitted | 40 | 9.14 | 39.265 | 44.62 | 57.399 |

Primary comparison uses zero for both headings. Wall and fitted are sensitivity tests. The fitted test rotates Flight 39 too. Frame expiry 100 ms, peer fit 4 cm.

Sharing helped flight 40 in two scenarios and hurt it in the third. The active peer constraints at the last solve numbered 16, 15 and 14 respectively. A higher count alone cannot establish that a match is accurate. Flight 39 has the same estimated trajectory in both modes because it is the reference.

[All scores](scores.csv) include the number of occupied and free cells. The shared grids matched on both peers. They covered 53.05, 52.99 and 52.80 m² respectively at 5 cm resolution. Vicon tracks position. The hand-measured room sketch omits a left-wall recess 1.11 m long and 0.18 m deep. Coverage does not establish wall accuracy.

## Where did 2.5° come from?

The start box faces along a wall. The flights began about 9 mm apart. Independent PX4 local headings do not establish a common direction. The raw Vicon marker orientation was unreliable. The dataset instead aligned each PX4 trajectory with its Vicon path. The fitted headings differ by 5.46°. The residual position RMSEs of 37.6 and 48.2 cm are not angular errors. This comparison is partly dependent on estimated trajectories.

[The wall analysis](wall_fit.py) uses 3.5 seconds of stationary ToF data before arming. It takes the median axial depth D for each selected column across rows 3 and 4 and time, keeping statuses 5 and 9. Indices start at zero. The column angle is (3.5 − column) × 45° / 8. Fit 1/D = a × tan(angle) + b by least squares. Subtract the two atan(a/b) wall angles for each sensor, flight 40 minus flight 39.

| Sensor | Columns | Difference |
|---|---|---:|
| Left S3 | 0–3 | 2.142° |
| Rear S5 | 1–4 | 2.522° |
| Left S3, wider selection | 0–4 | 1.091° |
| Rear S5, wider selection | 0–5 | 4.073° |

The first two manually selected sections appeared to see consistent surfaces. We rounded the rear estimate to 2.5° as a plausible test case, supported by the left estimate. Changing columns affects the fit. The geometry is nominal and the absolute direction of the walls in Vicon is uncertain. None of these cases establishes the true starting yaw. [Wall fit results](wall_angles.csv)

## Replay and scoring

- Use recorded ESP telemetry and native 8×8 ToF at 15 Hz. No ULog substitution, added sensor noise, packet loss or jump correction. ESP send timestamps bound availability because exact arrival times are unknown.
- The host compiles SAFMC acquisition, timing, motion history, projection, ICP, optimization and grid code. The host replaces device scheduling and radio transport. It reconstructs measurement time from recorded readiness, integration and clock data, including the firmware fallback. The limits are 100 ms frame age and 110 ms motion bracket. Projection uses axial depth and a ±10° world-horizontal band.
- Collect five snapshots at 80 ms spacing per node. Request nodes every 1.5 s, delaying when telemetry is stale. Use the first 64 nodes and optimize every fifth node through node 59, with 12 commits. No additional final solve.
- Translate to the measured start of flight 39 and rotate the common frame by its assumed heading. Rotate each local PX4 track by its configured start heading relative to its initial PX4 yaw. The viewer places forward up and right to the right. Vicon never enters ICP or PGO as a pose constraint.
- Estimate clock offset and skew from the lower envelope of telemetry arrival times. Exclude occlusions, outliers and discontinuities. Interpolate within valid Vicon segments at node reference times. Score the final XY positions on 45 nodes for flight 39 and 30 for flight 40. Do not refit the finished paths. Missing coverage limits interpretation.
- The same room and recordings are reused throughout. Treat this as sensitivity analysis on two recordings, not independent validation of a calibration.

## Reproduce locally

Use Python 3.11+, NumPy, pandas, Git and GCC. On Windows include winpthreads and use Git Bash for the commands below. These commands assume the three checkouts are siblings and the data directory contains runs/ and common/. Use a clean folder for the clones. Set SAFMC_HOME and SIM_HOME to override their locations.

~~~sh
git clone https://github.com/yuxuan-tokin/SAFMC_SWARM_SLAM.git
git clone https://github.com/yuxuan-tokin/SAFMC-3D.git
git clone https://github.com/yuxuan-tokin/SAFMC-Flight-Replay.git
cd SAFMC-Flight-Replay
git -C ../SAFMC_SWARM_SLAM checkout --detach 7b34e73d47003e1d631d6deea1efc6e50572e9e0
git -C ../SAFMC-3D checkout --detach "$(cat sim-revision.txt)"
python -m pip install numpy pandas
export DRONE8_DATA=/path/to/drone8_flight_dataset_20261211
python wall_fit.py
python run.py
~~~

In PowerShell use Get-Content sim-revision.txt for the simulation revision and set $env:DRONE8_DATA to the dataset path. The runner checks both revisions. Open results/zero/replay.html, results/wall/replay.html or results/fitted/replay.html in a browser to compare final maps or play the timeline.

The Windows run used firmware 7b34e73 and simulation 74774e1. The simulation supplies the C host and radio scheduler. The firmware supplies the SLAM implementation.

Keep generated viewers, telemetry, logs and recording files local. Only code and aggregate measurements are versioned.
