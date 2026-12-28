# LIO-SAM-V2 baseline

Reference results from LIO-SAM-V2 (`80252e9`, `ros2` branch) on the campus bag (Velodyne, 408 s, 4,043 scans), and the tools behind them.

| Path error against GPS, metres | median | 95% | max |
|---|---|---|---|
| LIO-SAM-V2 `ref1`, `ref2`, `ref3` | 9.91, 4.24, 8.22 | 35.5, 14.4, 19.6 | 43.0, 16.4, 22.8 |
| LIO-SAM-V2 `stock1` | 893 | 4062 | 4201 |
| lio-sam-offline, same settings | 0.31 | 0.76 | 1.73 |
| lio-sam-offline, keyframes 1 m apart | 0.30 | 0.72 | 1.72 |
| the same, with loop closure (5 loops, all at the end) | 0.31 | 0.67 | 1.63 |
| the same, with travel during each scan corrected (`accepted.csv`) | 0.28 | 0.65 | 1.66 |

- `ref1` to `ref3`: `lio-sam-v2.patch` applied (reads the `sensor` setting, uses reliable queues), played at 0.4x speed, no scans lost. They still differ from each other by 7 to 15 m (RMSE), so they are **not** a usable accuracy target. GPS is.
- `stock1`: only the `sensor` fix, normal speed. It lost 40% of the scans and diverged.
- Given the same input, every stage of ours matches LIO-SAM-V2's code to 0.1 mm over 100 scans (`stages/`). The gap above therefore comes from how data reaches the stages under ROS. The likely cause is IMU samples lost or late, which has not been proven.
- The GPS is an ordinary receiver, good to about a metre.

## Tools
```bash
# map the campus bag, then check the GPS error and that the path is unchanged; see ../README.md
tests/baseline/check_campus.py BAG_FOLDER

# compare trajectories (needs numpy; --bag also needs rosbags and pyproj)
tests/baseline/evaluate.py --bag BAG_FOLDER MAP_FOLDER tests/baseline/trajectories/ref1.csv

# run LIO-SAM-V2 itself; needs ROS 2 Jazzy and a workspace built with lio-sam-v2.patch
tests/baseline/run_lio_sam_v2.py WORKSPACE BAG PARAMS.yaml RUN_FOLDER

# compare stage by stage, with the same workspace sourced
cmake -S tests/baseline/stages -B build-stages -DLIO_SAM_V2=WORKSPACE/src/lio_sam && cmake --build build-stages
ROS_AUTOMATIC_DISCOVERY_RANGE=OFF build-stages/compare_stages BAG PARAMS.yaml 100
```
