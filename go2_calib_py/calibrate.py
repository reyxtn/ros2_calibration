"""Stage 7: one-command extrinsic calibration of the Go2 sensors.

Usage:
    python3 calibrate.py <bag folder> [--start 0] [--end 20]

The robot must lie still on a flat floor between --start and --end seconds.
"""
import argparse
import numpy as np
import os
import yaml
from datetime import datetime
from bag_utils import read_cloud, read_depth_cloud
from calib_utils import (level_cloud, prepare, icp_multi_start,
                         planar_icp_multi_start, count_agreeing,
                         matrix_to_xyz_rpy, xyz_rpy_to_matrix, yaw_of)

# ---- Fixed knowledge (change these only if the hardware changes) ----
L1_XYZ_IN_BASE = (0.29, 0.0, -0.047)      # from the Go2 URDF
UP = {                                     # rough "up" direction in each sensor frame
    'l1': (0, 0, -1),                      # L1 is mounted upside down
    'hesai': (0, 0, 1),
    'camera': (0, 0, 1),
}
MIN_FITNESS = 0.3                          # below this, the alignment is suspicious
MIN_AGREEING = 2                           # at least 2 starts must find the same answer
MAX_SPREAD_CM = 5.0
MAX_SPREAD_DEG = 2.0

def check(name, results):
    """Print the quality of an alignment and return it as a dict."""
    fitness, error, T = results[0]
    agreeing = count_agreeing(results)
    ok = bool(fitness >= MIN_FITNESS and agreeing >= MIN_AGREEING)
    print(f'  {name}: yaw {np.degrees(yaw_of(T)):7.1f} deg, fitness {fitness:.3f}, '
          f'error {error:.3f} m, agreeing starts {agreeing}/{len(results)}'
          f'  -> {"OK" if ok else "WARNING: check this result in RViz2"}')
    return {'fitness': float(fitness), 'error': float(error),
            'agreeing': agreeing, 'ok': ok}


def calibrate(bag, start, end):
    """Run the whole pipeline. Returns ({child_frame: 4x4 T}, quality dict)."""
    print('[1/4] Reading the bag ...')
    l1, n_l1 = read_cloud('/utlidar/cloud', start, end, bag)
    hesai, n_hs = read_cloud('/lidar_points', start, min(end, start + 5), bag)
    cam, n_cam = read_depth_cloud(start, min(end, start + 10), bag)
    print(f'  L1 {n_l1} frames, Hesai {n_hs} frames, camera {n_cam} depth images')

    print('[2/4] Finding the floor for each sensor ...')
    T_l1, l1_lv = level_cloud(l1, UP['l1'])
    T_hs, hs_lv = level_cloud(hesai, UP['hesai'])
    T_cam, cam_lv = level_cloud(cam, UP['camera'], use_wall=True)
    for name, T in [('L1', T_l1), ('Hesai', T_hs), ('camera', T_cam)]:
        _, _, height, roll, pitch, _ = matrix_to_xyz_rpy(T)
        print(f'  {name}: roll {roll:.3f}, pitch {pitch:.3f}, height {height:.3f} m')

    print('[3/4] Aligning (this takes a while) ...')
    res_hs = icp_multi_start(prepare(l1_lv, 0.08, 99, 0.6, 8.0, 0.05),
                             prepare(hs_lv, 0.08, 99, 0.6, 8.0, 0.05))
    res_cam = planar_icp_multi_start(prepare(cam_lv, 0.05, 0.7, 0.0, 1.5, 0.02),
                                     prepare(l1_lv, 0.05, 0.7, 0.0, 3.0, 0.02))
    quality = {'hesai_lidar': check('L1 -> Hesai', res_hs),
               'camera_link': check('camera -> L1', res_cam)}

    print('[4/4] Chaining the transforms ...')
    # L1 in base_link: rotation from its floor, position from the URDF, yaw = 0
    T_base_l1 = np.eye(4)
    T_base_l1[:3, :3] = T_l1[:3, :3]
    T_base_l1[:3, 3] = L1_XYZ_IN_BASE
    # Hesai: Hesai -> L1 -> base_link
    T_hesai_l1 = np.linalg.inv(T_hs) @ res_hs[0][2] @ T_l1
    T_base_hesai = T_base_l1 @ np.linalg.inv(T_hesai_l1)
    # Camera: camera_link -> camera floor -> L1 floor -> L1 -> base_link
    T_base_cam = T_base_l1 @ np.linalg.inv(T_l1) @ res_cam[0][2] @ T_cam

    tfs = {'utlidar_lidar': T_base_l1,
           'hesai_lidar': T_base_hesai,
           'camera_link': T_base_cam}
    return tfs, quality


def calibrate_windows(bag, windows):
    """Calibrate on several still windows and take the median of each number.

    Returns ({child: 4x4 T}, {child: quality summary}).
    """
    values = {}                    # child -> list of (x, y, z, roll, pitch, yaw)
    oks = {}                       # child -> list of per-window ICP checks
    for start, end in windows:
        print(f'\n===== window {start:g}-{end:g} s =====')
        tfs, quality = calibrate(bag, start, end)
        for child, T in tfs.items():
            values.setdefault(child, []).append(matrix_to_xyz_rpy(T))
            oks.setdefault(child, []).append(quality.get(child, {'ok': True})['ok'])

    final, summary = {}, {}
    for child, rows in values.items():
        v = np.array(rows)
        final[child] = xyz_rpy_to_matrix(*np.median(v, axis=0))
        spread = v.max(axis=0) - v.min(axis=0)
        spread_cm = [round(float(s) * 100, 1) for s in spread[:3]]
        spread_deg = [round(float(np.degrees(s)), 2) for s in spread[3:]]
        ok = (all(oks[child]) and max(spread_cm) <= MAX_SPREAD_CM
              and max(spread_deg) <= MAX_SPREAD_DEG)
        summary[child] = {'windows': len(rows), 'spread_xyz_cm': spread_cm,
                          'spread_rpy_deg': spread_deg, 'ok': bool(ok)}
    return final, summary


LAUNCH_HEADER = '''"""Generated by calibrate.py on {date}. Do not edit by hand: rerun calibrate.py."""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
'''

LAUNCH_NODE = '''        Node(package='tf2_ros', executable='static_transform_publisher',
             name='tf_base_link_to_{child}',
             # Old argument order, works on Foxy and Jazzy: x y z yaw pitch roll parent child
             arguments=['{x:.4f}', '{y:.4f}', '{z:.4f}',
                        '{yaw:.4f}', '{pitch:.4f}', '{roll:.4f}',
                        'base_link', '{child}']),
'''


def save_results(tfs, quality, out_dir, bag, start, end):
    """Write calib_result.yaml (for people) and go2_sensors.launch.py (for ROS)."""
    os.makedirs(out_dir, exist_ok=True)
    date = datetime.now().isoformat(timespec='seconds')

    # 1. YAML: numbers + where they came from + quality
    result = {
        'created': date,
        'bag': os.path.basename(os.path.normpath(bag)),   # folder name only, no absolute path
        'still_period_s': [start, end],
        'parent_frame': 'base_link',
        'transforms': {},
        'quality': quality,
    }
    for child, T in tfs.items():
        x, y, z, roll, pitch, yaw = (round(float(v), 4) for v in matrix_to_xyz_rpy(T))
        result['transforms'][child] = {'xyz': [x, y, z], 'rpy': [roll, pitch, yaw]}
    yaml_path = os.path.join(out_dir, 'calib_result.yaml')
    with open(yaml_path, 'w') as f:
        yaml.safe_dump(result, f, sort_keys=False)

    # 2. Launch file: one static_transform_publisher per sensor
    text = LAUNCH_HEADER.format(date=date)
    for child, T in tfs.items():
        x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(T)
        text += LAUNCH_NODE.format(child=child, x=x, y=y, z=z,
                                   roll=roll, pitch=pitch, yaw=yaw)
    text += '    ])\n'
    launch_path = os.path.join(out_dir, 'go2_sensors.launch.py')
    with open(launch_path, 'w') as f:
        f.write(text)

    return yaml_path, launch_path


def main():
    parser = argparse.ArgumentParser(description='Go2 extrinsic calibration')
    parser.add_argument('bag', help='bag folder (the one with metadata.yaml)')
    parser.add_argument('--start', type=float, default=0.0,
                        help='start of the still period (s)')
    parser.add_argument('--end', type=float, default=60.0,
                        help='end of the still period (s)')
    parser.add_argument('--window', type=float, default=20.0,
                        help='length of each calibration window (s)')
    parser.add_argument('--out', default='calib_output',
                        help='folder for the result files')
    args = parser.parse_args()

    # Split [start, end] into windows: 0-20, 20-40, 40-60, ...
    windows = []
    t = args.start
    while t + args.window <= args.end + 1e-9:
        windows.append((t, t + args.window))
        t += args.window
    if not windows:                                  # still period shorter than one window
        windows = [(args.start, args.end)]

    tfs, summary = calibrate_windows(args.bag, windows)

    print(f'\nResult = median of {len(windows)} windows (parent frame: base_link)')
    for child, T in tfs.items():
        x, y, z, roll, pitch, yaw = matrix_to_xyz_rpy(T)
        s = summary[child]
        print(f'  {child:14s} xyz ({x:.3f}, {y:.3f}, {z:.3f})  '
              f'rpy ({roll:.3f}, {pitch:.3f}, {yaw:.3f})')
        print(f'  {"":14s} spread xyz {s["spread_xyz_cm"]} cm, rpy {s["spread_rpy_deg"]} deg'
              f'  -> {"OK" if s["ok"] else "WARNING"}')

    yaml_path, launch_path = save_results(tfs, summary, args.out,
                                          args.bag, args.start, args.end)
    print(f'\nSaved {yaml_path}')
    print(f'Saved {launch_path}')
    print(f'Publish all TFs with:  ros2 launch {launch_path}')

    if not all(s['ok'] for s in summary.values()):
        print('\nWARNING: some results are not reliable (see spread above).')
        print('Check them in RViz2, or record a new bag at a real wall corner.')


if __name__ == '__main__':
    main()
