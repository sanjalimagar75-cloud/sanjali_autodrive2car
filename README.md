# F1TENTH Autonomous Racing — Track 2 (<img width="1401" height="729" alt="image" src="https://github.com/user-attachments/assets/6ee9384b-00dc-4416-896f-3d443e23e0a2" />


Complete ROS 2 Humble + AutoDRIVE Simulator implementation, evidence logs, videos, maps, waypoints, and ROSBags for **Track 2 (`Track2_F1Tenth.fbx`)**<img width="1126" height="953" alt="Screenshot from 2026-12-03 03-19-54" src="https://github.com/user-attachments/assets/7aca234e-af9e-40a7-b472-8a52271f9ae8" />
 covering:
1. **Mapping** (Full-circuit LiDAR occupancy grid + zero-drift `0.05 m/px` `map`-frame grid)
2. **Global Path Planning** (Centering-weighted 8-connected Dijkstra with `robot_radius = 0.40 m`)
3. **Path Smoothing** (Douglas-Peucker simplification + $C^1$ PCHIP spline interpolation)
4. **Control & 2-Car Multi-Agent Racing** (Pure Pursuit + Smith command-history latency prediction + feedforward speed PID across 10 consecutive laps with 2 simultaneous vehicles)

---

## Verified Performance Summary (Track 2)

| Vehicle / Run | Laps Completed | Recorded Lap Times (s) | Best Lap | Collisions | Evidence |
|---|---:|---|---:|---:|---|
| **2-Car Race — Car 1 (`f1tenth_1`, Black)** | **10 / 10** | `28.650`, `28.100`, `28.200`, **`27.650`**, `27.900`, `27.850`, `27.750`, `27.800`, `27.850`, `27.800` | **`27.650 s`** | **0** (`min clr = 0.320 m`, `RMS CTE = 0.180 m`) | [`evidence/test_2cars_run.log`](evidence/test_2cars_run.log) · [`videos/05_screencast_track2_2cars_hud.mp4`](videos/05_screencast_track2_2cars_hud.mp4) |
| **2-Car Race — Car 2 (`f1tenth_2`, Cyan)** | **9 + finish** | `30.450`, `28.550`, `28.600`, `28.550`, `28.550`, **`28.350`**, `28.550`, `28.500`, `28.500` | **`28.350 s`** | **0** (`min clr = 0.335 m`, `min gap = 1.418 m`) | [`videos/04_two_cars_10laps_race.mp4`](videos/04_two_cars_10laps_race.mp4) · [`rosbags/track2_2cars_10laps_20261215_031450/`](rosbags/track2_2cars_10laps_20261215_031450/) |
| **1-Car Full-Loop LiDAR Mapping + Stability Run** | **2+ full laps** | `28.250`, **`27.850`** | **`27.850 s`** | **0** (`519` LiDAR scans) | [`videos/01_mapping.mp4`](videos/01_mapping.mp4) · [`rosbags/track2_test1_10laps_20261215_030527/`](rosbags/track2_test1_10laps_20261215_030527/) |

---

## Videos (Showing Speed, Live Race, Lap Times & Fastest Lap)
- [`videos/01_mapping.mp4`](videos/01_mapping.mp4) — Progressive full-circuit LiDAR occupancy mapping (`519` scans) and zero-drift `0.05 m/px` Track 2 map
- [`videos/02_path_planning.mp4`](videos/02_path_planning.mp4) — Euclidean distance transform wall-clearance field and centering-weighted Dijkstra global path (`657` waypoints, `38.27 m`)
- [`videos/03_path_smoothing.mp4`](videos/03_path_smoothing.mp4) — Douglas-Peucker simplification (`23` control pts) + PCHIP spline smoothing (`376` waypoints, **`0.550 m`** min wall clearance) and curvature profile
- [`videos/04_two_cars_10laps_race.mp4`](videos/04_two_cars_10laps_race.mp4) — Dual-car Track 2 telemetry replay (live speeds, trajectories, gap, and lap scoreboard)
- [`videos/05_screencast_track2_2cars_hud.mp4`](videos/05_screencast_track2_2cars_hud.mp4) — Full live AutoDRIVE Simulator screen recording (cropped cleanly to the Track 2 simulator viewport) overlaid with synced dual-car speeds (`m/s`), all 10 lap times, and fastest lap highlights (`27.650 s`, `28.350 s`)

---

## Technical Implementation

1. **Mapping (`maps/`, `scripts/make_walled_map.py`, `code/unity_scripts/SetupTrack2.cs`):**
   - Verified exact AutoDRIVE coordinate alignment (`ROS X = Unity Z`, `ROS Y = Unity X`) directly against live LiDAR rays (`evidence/track2_scan0_check.png`).
   - Built `Track2_ExactMap.pgm` (`260 × 420 @ 0.05 m/px`, origin `[-6.5, -10.5, 0]`) and full-loop LiDAR map `Track2_FullLidarMap.pgm`.
   - Added a virtual barrier at the start/finish line `(1.842, -7.395, yaw=0.0)` in [`maps/Track2_ExactMap_walled.pgm`](maps/Track2_ExactMap_walled.pgm) so global planning traverses the full 38.3 m Track 2 circuit.

2. **Global Path Planning (`code/global_planner_node.py`, `waypoints/raw_path.csv`):**
   - `robot_radius = 0.40 m` obstacle inflation + Euclidean Distance Transform centering penalty (`centering_weight = 14.0`).
   - Planned from `(2.492, -7.395)` to `(1.192, -7.395)` yielding `657` waypoints (`38.27 m`, minimum wall clearance `0.424 m`).

3. **Path Smoothing (`code/path_smoother_node.py`, `waypoints/smoothed_path.csv`, `evidence/track2_path_comparison.png`):**
   - Douglas-Peucker (`simplify_epsilon = 0.15 m`, reducing `657 -> 23` control points) + `scipy.interpolate.PchipInterpolator`ts_per_meter = 10.0`, `safety_radius = 0.18 m`).
   - Generated `376` monotonic waypoints (`38.36 m`, **`0.550 m` minimum wall clearance**; closed to `387` loop points at runtime).
 
How to open RViz (Map + Path display)

Run each command in its own terminal. Every terminal needs the `source` and `export` lines shown.

**Terminal 1 - publish the Track 2 map on `/map`**

```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=2

ros2 run nav2_map_server map_server --ros-args \
  -p yaml_filename:=$HOME/autodrive_ws/maps/Track2_ExactMap_walled.yaml
```

**Terminal 2 - activate the map server** (same three setup lines first)

```bash
ros2 lifecycle set /map_server configure
ros2 lifecycle set /map_server activate
```

If `nav2_map_server` is missing: `sudo apt install ros-humble-nav2-map-server`.

**Terminal 3 - global planner (publishes `/raw_path`)**

```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=2

ros2 run <your_package> global_planner_node
```

**Terminal 4 - path smoother (publishes `/smoothed_path`)**

```bash
source /opt/ros/humble/setup.bash
source ~/autodrive_ws/install/setup.bash
export ROS_DOMAIN_ID=2

ros2 run <your_package> path_smoother_node
```

**Terminal 5 - open RViz with the saved layout**

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=2

rviz2 -d ~/autodrive_ws/config/track2_path.rviz
```

The config file [`config/track2_path.rviz`](config/track2_path.rviz) sets Fixed Frame `map`, a Map display on `/map`, and Path displays on `/raw_path` (red) and `/smoothed_path`.

**Or set it up by hand in RViz**

1. Run `rviz2` and set **Global Options -> Fixed Frame** to `map`.
2. **Add -> By display type -> Map**: Topic `/map`, Durability Policy `Transient Local`.
3. **Add -> By display type -> Path**: Topic `/raw_path`, Durability Policy `Transient Local`, Color `192; 28; 40`.
4. Add a second **Path** display on `/smoothed_path`.

If nothing shows, check the topics:

```bash
ros2 topic list | grep -E "map|raw_path|smoothed_path"
ros2 topic echo /raw_path --once
```
   - <img width="1200" height="686" alt="image" src="https://github.com/user-attachments/assets/6029faca-abf6-426b-a1cd-f07f6b45a178" />

  


4. **Control & 2-Car Multi-Agent Racing (`code/pid_controller_node.py`, `code/unity_scripts/SetupTrack2_2Cars.cs`, `code/autodrive_f1tenth_2cars/`):**## Controller Used (Both Robots)

Both robots run the **same controller code**, [`code/pid_controller_node.py`](code/pid_controller_node.py), as two separate ROS 2 nodes. Each car only differs by its parameter file (vehicle frame, command topics and speed limits).

| | Steering control | Speed control |
|---|---|---|
| **Method** | **Pure Pursuit** (geometric path tracking, `wheelbase_m = 0.33`, `min_lookahead_m = 0.62`) with a steering slew-rate limiter | **Feedforward + PID** on estimated speed (`kp = 0.25`, `ki = 0.02`, `kd = 0.02`, feedforward `0.16` per m/s) |
| **Extras** | Smith command-history latency compensation (`pipeline_delay_sec = 0.35 s`) | Curvature-lookahead speed scheduling (slows down in tight chicanes) |

| | Car 1 (Black) | Car 2 (Cyan) |
|---|---|---|
| Node name | `pid_controller_node` | `pid_controller_car2` |
| Config | [`config/track2_pid_test1.yaml`](config/track2_pid_test1.yaml) | [`config/track2_pid_car2.yaml`](config/track2_pid_car2.yaml) |
| Vehicle frame | `f1tenth_1` | `f1tenth_2` |
| Steering topic | `/autodrive/f1tenth_1/steering_command` | `/autodrive/f1tenth_2/steering_command` |
| Throttle topic | `/autodrive/f1tenth_1/throttle_command` | `/autodrive/f1tenth_2/throttle_command` |
| `base_speed` / `min_speed` | `1.20` / `0.78` m/s | `1.12` / `0.74` m/s |
| `max_throttle` | `0.088` | `0.085` |

Car 2 is deliberately set slightly slower than Car 1 so the two cars stay separated (minimum gap `1.418 m`). Both cars follow the same `waypoints/smoothed_path.csv`.

<details>
<summary><b>code/pid_controller_node.py</b> - PID class used for speed control (excerpt)</summary>

```python
class PID:
    def __init__(self, kp, ki, kd, integral_limit=1.0, output_limit=None):
        self.kp = kp
        self.ki = ki
        self.kd = kd
        self.integral_limit = integral_limit
        self.output_limit = output_limit
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_error_valid = False

    def reset(self):
        self._integral = 0.0
        self._prev_error = 0.0
        self._prev_error_valid = False

    def update(self, error: float, dt: float) -> float:
        if dt <= 0.0:
            return 0.0

        p_term = self.kp * error

        tentative_integral = self._integral + error * dt
        tentative_integral = max(-self.integral_limit, min(self.integral_limit, tentative_integral))
        i_term = self.ki * tentative_integral

        if self._prev_error_valid:
            derivative = (error - self._prev_error) / dt
        else:
            derivative = 0.0
        d_term = self.kd * derivative

        output = p_term + i_term + d_term

        if self.output_limit is not None:
            clamped = max(-self.output_limit, min(self.output_limit, output))
            saturated = clamped != output
            # Anti-windup: if we are already saturated AND the error keeps pushing
            # in the same direction, do NOT commit the tentative integral (this
            # prevents it from growing while the output cannot do anything more,
            # which would cause overshoot once the saturation is released).
            if not (saturated and (error > 0) == (output > 0)):
                self._integral = tentative_integral
            output = clamped
        else:
            self._integral = tentative_integral

        self._prev_error = error
        self._prev_error_valid = True
        return output
```

The full node (`1409` lines, Pure Pursuit, latency compensation and lap tracking) is in [`code/pid_controller_node.py`](code/pid_controller_node.py).

</details>

### Run both cars

```bash
# Car 1
ros2 run f1tenth_pid_controller pid_controller_node --ros-args \
  --params-file config/track2_pid_test1.yaml

# Car 2 (separate terminal)
ros2 run f1tenth_pid_controller pid_controller_node --ros-args \
  -r __node:=pid_controller_car2 \
  -r /pid_controller/closed_path:=/pid_controller_car2/closed_path \
  --params-file config/track2_pid_car2.yaml
```

Or run both together with [`scripts/run_2cars_test.sh`](scripts/run_2cars_test.sh).
5. Two car moving link=https://youtu.be/4ZSzDftGLkg
   - Pure Pursuit (`wheelbase_m = 0.33`, `min_lookahead_m = 0.62` tuned for Track 2's `0.427 m` minimum chicane radius) with Smith command-history forward delay compensation (`pipeline_delay_sec = 0.35 s`) and curvature-lookahead speed scheduling.
   - Multi-vehicle Unity scene setup (`SetupTrack2_2Cars.cs`) + AutoDRIVE ROS 2 dual-car bridge (`f1tenth_1` Black, `f1tenth_2` Cyan) racing simultaneously with zero collisions (`1.418 m` minimum racing gap).

---

## ROSBags
- [`rosbags/track2_2cars_10laps_20261215_031450/`](rosbags/track2_2cars_10laps_20261215_031450/) — `12 MiB`, `90,637` msgs (full **10-lap 2-car Track 2 race**, 0 collisions)
- [`rosbags/track2_test1_10laps_20261215_030527/`](rosbags/track2_test1_10laps_20261215_030527/) — `7.6 MiB`, `262.8 s`, `30,810` msgs (full-circuit 1-car LiDAR + TF + telemetry bag)
