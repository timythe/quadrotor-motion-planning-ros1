# Reproduction and measurements

All times below are simulation times unless labeled as computation. These runs used GCC 14.2, Eigen 3.4.0 and, for the rigid-body test, Boost 1.90. The repository includes output from a single run per case. No real ROS log or flight recording was supplied with the source archive.

## Reference tracking with zero tracking error

Run `bash tests/run.sh` at the repository root. The [twelve rows](../benchmarks/replay.csv) cover both modes in an empty map, seeds 7, 17 and 27, failure of planning call three, and a sensor outage. Checks include trajectory continuity, polynomial coefficient conversion, containment, derivative limits and comparison with the hidden map at 2 ms intervals.

The [demo table](../benchmarks/trace.csv) comes from `bash demo.sh SCENE MODE`. The demonstration records the reference every 100 ms plus the terminal frame, checks padded occupancy every 20 ms, and includes the slalom instead of the outage. The slalom has alternating floor-to-ceiling walls at approximately −8, −2 and 4 m along x. The kino run needed 36 planning calls and three backups. The rolling run needed 40 calls and one backup.

## Rigid-body closed loop

[Measurements](../benchmarks/closed_loop.csv) came from a separate simulation harness with a 1 kHz rigid-body and motor model, 100 Hz SO3 tracking, 50 Hz planning supervision and 10 Hz sensing. The harness starts at hover rotor speed. This distribution excludes the original course simulator. The table is supplied as a measurement record, separate from the reproducible standalone test.

| Scene | Geometric time | Kino time | Geometric RMSE | Kino RMSE | Kino peak error |
| --- | ---: | ---: | ---: | ---: | ---: |
| Empty | 12.86 s | 12.86 s | 15.05 mm | 15.05 mm | 20.83 mm |
| Seed 7 | 18.92 s | 17.40 s | 13.79 mm | 12.07 mm | 28.37 mm |
| Seed 17 | 21.26 s | 19.98 s | 13.37 mm | 12.87 mm | 30.04 mm |
| Seed 27 | HOLD | HOLD | 15.39 mm | 14.45 mm | 33.45 mm |
| Third call fails | 15.36 s | 15.36 s | 13.59 mm | 13.59 mm | 20.83 mm |

On seed 7, kino reached the goal 1.52 s earlier, while the maximum position error rose from 27.30 to 28.37 mm. Seed 27 ended in a hold because the goal lay in the inflated region. No listed SO3 run recorded an occupied or inflated sample. Sampling cannot establish a continuous-time guarantee.

## Data conventions

- The start is (−14, 0, 1.5) m and the goal is (10, 0, 1.5) m. The 30 × 30 × 4 m grid uses 0.2 m cells. Each fixture lists occupied voxel indices as `(x*150+y)*20+z`. Snapshots avoid random-engine differences between machines.
- `sim_s` is simulated elapsed time until exit, even for HOLD. `p95_ms` is the run's 95th percentile of total planning time measured on the host. It varies with host load.
- `tracking_rmse_m` is the RMS Euclidean distance between simulated and reference positions. `goal_error_m` measures terminal distance to the requested goal.
- `stops` counts fallback events. `expanded` accumulates popped non-stale search nodes. `primitives` counts actions along returned paths and excludes terminal cubic connections.
- For live measurements, `python3 tools/summarize_ros.py /tmp/hw9_phase5.csv` groups the independent evaluator log by mode and seed. RUNNING snapshots are skipped. Each arrival contributes one run to the means. Replaced or interrupted runs are counted separately.

## Regenerate the demonstration

From the repository root with Python 3, Pillow 9.2+ and DejaVu Sans installed, run the following.

```bash
bash demo.sh 17 kino
python3 tools/check_trace.py out/17_kino.json
python3 tools/render_demo.py out/17_kino.json out/seed17.gif
bash demo.sh slalom kino
python3 tools/render_demo.py out/slalom_kino.json out/slalom.gif
```

The GIFs accelerate reference time by approximately 2.5×. Each observer view uses a horizontal obstacle slice at 1.5 m and projects the 3D route into XY. The quadrotor icon marks position, with schematic orientation.
