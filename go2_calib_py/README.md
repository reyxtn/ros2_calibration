# go2_calib_py: extrinsic calibration for the Unitree Go2 sensors

## What it does

`calibrate.py` reads one rosbag recorded while the robot lies still on a flat
floor and automatically estimates the extrinsics (sensor poses) of

- `base_link -> utlidar_lidar` (Unitree L1 LiDAR)
- `base_link -> hesai_lidar` (Hesai XT16)
- `base_link -> camera_link` (Intel RealSense D435i)

It writes a YAML file with the numbers and quality checks, and a ROS 2 launch
file that publishes all three transforms with `static_transform_publisher`.

## Requirements

- ROS 2 Foxy or Jazzy, with `rosbag2_py` and `sensor_msgs_py` (both come with ROS 2).
  Source ROS before running: `source /opt/ros/<distro>/setup.bash`.
- Python 3.8 or newer.
- Python packages: `pip install -r requirements.txt` (numpy, scipy, open3d, pyyaml).
- The bag must use the **sqlite3** storage format (`.db3`).

## Recording a calibration bag

- Put the robot down (lying on its belly) on a flat floor and keep it still for
  **at least 60 seconds**.
- Record these topics:

  ```bash
  ros2 bag record -s sqlite3 /utlidar/cloud /lidar_points \
      /camera/depth/image_rect_raw /camera/depth/camera_info
  ```

- Best place: a **wall corner**, where all three sensors can see two walls and
  the floor. More walls give a more accurate horizontal position (x, y).
- Make sure there is no glass in front of the camera.

## Usage

```bash
python3 calibrate.py <bag folder> [--start 0] [--end 60] [--window 20] [--out calib_output]
```

| Option     | Default        | Meaning                                         |
|------------|----------------|-------------------------------------------------|
| `bag`      | (required)     | bag folder (the one with `metadata.yaml`)       |
| `--start`  | `0`            | start of the still period (s from bag start)    |
| `--end`    | `60`           | end of the still period (s)                     |
| `--window` | `20`           | length of each calibration window (s)           |
| `--out`    | `calib_output` | folder for the result files                     |

A run on a 60 s bag takes about 20-30 s. Then publish the transforms with:

```bash
ros2 launch calib_output/go2_sensors.launch.py
```

`tools/view_npy.py <file.npy>` is a small Open3D viewer for (N, 3) point arrays,
useful for debugging.

## Method

1. **Floor -> roll, pitch, height.** For each sensor, a plane is fitted to the
   floor with RANSAC + SVD refinement. The floor normal gives roll and pitch,
   and the plane distance gives the sensor height. The camera sees only a
   narrow strip of floor, so a vertical wall is also used to fix its pitch.
   RANSAC is plain numpy with a fixed seed, so the same bag always gives the
   same result.
2. **Leveled clouds -> yaw, x, y.** After leveling, only yaw, x and y are unknown.
   - L1 <-> Hesai: Open3D 3D ICP started from 24 yaw angles (every 15 deg).
   - camera <-> L1: our own planar ICP (yaw, x, y only) started from 36 yaw
     angles (every 10 deg).
   The best start is used; at least 2 starts must agree on the yaw.
3. **Chain to base_link through the L1.** The L1 position comes from the Go2
   URDF (x = 0.29, z = -0.047). We assume y = 0 and yaw = 0 for the L1, and
   that the body is parallel to the floor while the robot lies down.
4. **Several windows -> median.** The still period is split into windows
   (default 3 x 20 s). Each window is calibrated separately and the final
   result is the median of each number. If the spread between windows is above
   **5 cm or 2 deg**, or an ICP check fails, the result is marked `WARNING`.

## Output files

Both are written to `--out` (default `calib_output/`); see `example_output/`.

- `calib_result.yaml`: creation time, bag folder name, still period, and for
  each sensor the transform from `base_link` (`xyz` in m, `rpy` in rad) plus a
  quality block (number of windows, spread in cm / deg, `ok`).
- `go2_sensors.launch.py`: one `static_transform_publisher` node per sensor.
  It uses the old argument order `x y z yaw pitch roll parent child`, which
  works on both Foxy and Jazzy.

## Results on the 2026-12-02 bag

Still period 0-60 s, 3 windows of 20 s. Parent frame: `base_link`.

| Child frame     | x (m)  | y (m)  | z (m)  | roll (rad) | pitch (rad) | yaw (rad) | spread xyz (cm) | spread rpy (deg)  | Status  |
|-----------------|--------|--------|--------|------------|-------------|-----------|-----------------|-------------------|---------|
| `utlidar_lidar` | 0.290  | 0.000  | -0.047 | -2.850     | -0.159      | 0.000     | 0.0, 0.0, 0.0   | 0.12, 0.20, 0.00  | OK      |
| `hesai_lidar`   | 0.218  | -0.037 | 0.095  | -0.082     | -0.004      | 2.660     | 6.9, 3.0, 0.7   | 0.68, 0.21, 0.07  | WARNING |
| `camera_link`   | 0.391  | 0.138  | 0.053  | 0.009      | -0.027      | 1.080     | 1.9, 1.0, 0.1   | 0.16, 0.06, 0.11  | OK      |

Sensor heights above the floor: L1 0.111 m, Hesai 0.245 m, camera 0.21 m.

## Known limitations

- **Hesai translation.** The scene in this bag has too few walls, so the Hesai
  x/y position is uncertain by about +/-4 cm (x differs by 7-9 cm between
  windows). The Hesai angles are stable.
- **Camera yaw.** The camera appears to be turned about 62 deg to the left.
  The real mounting direction still needs to be checked on the robot.
- **Assumptions.** Everything is chained through the L1, so the result depends
  on the L1 position from the URDF and on the assumption that the body is
  level (parallel to the floor) while the robot lies down.

## Next steps

- Record a new bag at a real wall corner.
- Check the "body is level" assumption with the IMU.
- Consider hand-eye calibration using walking data.
