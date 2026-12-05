"""Geometry helpers for Go2 calibration: floor/wall fitting, leveling, ICP and transform conversions."""
import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree


def to_cloud(pts):
    """numpy (N, 3) array -> Open3D point cloud."""
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts.astype(np.float64)))


def fit_floor(pts, threshold=0.02, iterations=1000, max_points=200000, seed=0):
    """Find the floor with RANSAC, then refine it using all floor points.

    This is a plain numpy RANSAC instead of Open3D's segment_plane: segment_plane
    runs in parallel and gave slightly different planes on every run, even with a
    fixed seed. Here a new generator is created with the same seed on every call,
    so the same input always gives exactly the same plane.

    Returns:
        n: unit normal, pointing from the floor toward the sensor
        d: sensor height above the floor (m)
        inliers: indices (into pts) of the floor points
    """
    pts = np.asarray(pts, dtype=np.float64)
    rng = np.random.default_rng(seed)

    # For speed, search for the best plane on a random subset of the points
    sample = pts
    if len(pts) > max_points:
        sample = pts[rng.choice(len(pts), max_points, replace=False)]

    best_count, best_n, best_d = -1, None, None
    for _ in range(iterations):
        p0, p1, p2 = sample[rng.choice(len(sample), 3, replace=False)]
        n = np.cross(p1 - p0, p2 - p0)
        length = np.linalg.norm(n)
        if length < 1e-9:                       # the 3 points are on one line, skip
            continue
        n = n / length
        d = -n @ p0
        count = np.count_nonzero(np.abs(sample @ n + d) < threshold)
        if count > best_count:
            best_count, best_n, best_d = count, n, d
    if best_n is None:
        raise RuntimeError('RANSAC could not fit any plane')

    # Inliers of the best plane among all points
    inliers = np.flatnonzero(np.abs(pts @ best_n + best_d) < threshold)

    # Refine: best-fit plane through all floor points (SVD)
    floor = pts[inliers]
    center = floor.mean(axis=0)
    _, _, vt = np.linalg.svd(floor - center, full_matrices=False)
    n = vt[2]                                   # direction with the least spread = normal
    d = -n @ center
    if d < 0:                                   # make the normal point toward the sensor
        n, d = -n, -d
    return n, d, inliers


def normal_to_roll_pitch(n):
    """Roll and pitch that rotate n onto +z. Yaw cannot be found from the floor."""
    roll = np.arctan2(n[1], n[2])
    pitch = -np.arcsin(n[0])
    return roll, pitch


def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def level_transform(roll, pitch, height):
    """4x4 transform from the sensor frame to its floor frame
    (origin on the floor right below the sensor, z up)."""
    T = np.eye(4)
    T[:3, :3] = rot_y(pitch) @ rot_x(roll)      # rotation part
    T[2, 3] = height                            # move up by the sensor height
    return T


def apply(T, pts):
    """Transform (N, 3) points with a 4x4 matrix."""
    return pts @ T[:3, :3].T + T[:3, 3]


def xyz_rpy_to_matrix(x, y, z, roll, pitch, yaw):
    """6 numbers -> 4x4 transform (same convention as static_transform_publisher)."""
    T = np.eye(4)
    T[:3, :3] = rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)
    T[:3, 3] = [x, y, z]
    return T


def matrix_to_xyz_rpy(T):
    """4x4 transform -> 6 numbers (x, y, z, roll, pitch, yaw)."""
    R = T[:3, :3]
    roll = np.arctan2(R[2, 1], R[2, 2])
    pitch = -np.arcsin(R[2, 0])
    yaw = np.arctan2(R[1, 0], R[0, 0])
    x, y, z = T[:3, 3]
    return x, y, z, roll, pitch, yaw

# ---------- Stage 7: reusable steps ----------

def find_floor(pts, up=(0, 0, 1), min_cos=0.7, max_planes=5, threshold=0.02):
    """Find the floor: the first plane whose normal points roughly 'up'.

    up: rough up direction in the sensor frame, e.g. (0, 0, -1) if mounted upside down.
    Returns n, d with the same meaning as fit_floor.
    """
    up = np.asarray(up, dtype=float)
    rest = pts
    for _ in range(max_planes):
        n, d, inliers = fit_floor(rest, threshold)
        if n @ up > min_cos:                  # angle to 'up' smaller than ~45 deg
            return n, d
        rest = np.delete(rest, inliers, axis=0)
    raise RuntimeError('No floor found: no plane has a normal close to "up"')


def find_wall(pts, floor_n, max_planes=3, max_cos=0.3, threshold=0.02):
    """Find a vertical plane (wall): its normal is nearly perpendicular to the floor normal.

    Returns the wall normal, or None if no wall is found.
    """
    rest = pts
    for _ in range(max_planes):
        n, d, inliers = fit_floor(rest, threshold)
        if abs(n @ floor_n) < max_cos:        # angle to the floor normal > ~73 deg
            return n
        rest = np.delete(rest, inliers, axis=0)
    return None


def level_cloud(pts, up=(0, 0, 1), use_wall=False):
    """Find the floor and move the cloud into its floor frame.

    use_wall: also use a vertical wall to fix the tilt the floor cannot measure well
              (needed when the visible floor is only a narrow strip, e.g. the camera).
    Returns T (sensor -> floor frame) and the leveled points.
    """
    n, d = find_floor(pts, up)
    if use_wall:
        w = find_wall(pts, n)
        if w is None:
            print('  (no vertical wall found, using the floor only)')
        else:
            on_floor = np.abs(pts @ n + d) < 0.02     # floor points, before changing n
            n = n - (n @ w) * w                       # remove the part along the wall normal
            n = n / np.linalg.norm(n)
            d = -np.median(pts[on_floor] @ n)         # height again, with the new normal
    roll, pitch = normal_to_roll_pitch(n)
    T = level_transform(roll, pitch, d)
    return T, apply(T, pts)



def prepare(pts, z_min, z_max, r_min, r_max, voxel):
    """Keep points in a height band and a horizontal range, then downsample."""
    r = np.hypot(pts[:, 0], pts[:, 1])
    keep = (pts[:, 2] > z_min) & (pts[:, 2] < z_max) & (r > r_min) & (r < r_max)
    return np.asarray(to_cloud(pts[keep]).voxel_down_sample(voxel).points)


def yaw_of(T):
    """Yaw angle (rad) of a 4x4 transform."""
    return np.arctan2(T[1, 0], T[0, 0])


def icp_multi_start(source, target, step_deg=15):
    """Full 3D ICP (Open3D) from many starting yaws, as in stage 5.

    Returns a list of (fitness, rmse, T), best fitness first.
    T moves source onto target.
    """
    src, tgt = to_cloud(source), to_cloud(target)
    reg = o3d.pipelines.registration
    p2p = reg.TransformationEstimationPointToPoint()
    results = []
    for start_deg in range(0, 360, step_deg):
        init = np.eye(4)
        init[:3, :3] = rot_z(np.radians(start_deg))
        coarse = reg.registration_icp(src, tgt, 0.3, init, p2p)
        fine = reg.registration_icp(src, tgt, 0.05, coarse.transformation, p2p)
        results.append((fine.fitness, fine.inlier_rmse, fine.transformation))
    results.sort(key=lambda r: -r[0])
    return results


def planar_icp_multi_start(source, target, step_deg=10):
    """Planar ICP (only yaw, x, y) from many starting yaws, as in stage 6.

    Both clouds must already be leveled. Returns a list of
    (fitness, median distance, T), best fitness first.
    """
    tree = cKDTree(target)

    def run(yaw, t):
        for max_dist in [0.4] * 20 + [0.15] * 20 + [0.05] * 20:   # coarse -> fine
            moved = source @ rot_z(yaw).T + [t[0], t[1], 0]
            dist, idx = tree.query(moved)
            ok = dist < max_dist
            if ok.sum() < 30:
                break
            p, q = moved[ok, :2], target[idx[ok], :2]
            cp, cq = p.mean(axis=0), q.mean(axis=0)
            H = (p - cp).T @ (q - cq)
            d_yaw = np.arctan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
            R = rot_z(d_yaw)[:2, :2]
            yaw += d_yaw
            t = R @ t + cq - R @ cp
        moved = source @ rot_z(yaw).T + [t[0], t[1], 0]
        dist, _ = tree.query(moved)
        return yaw, t, (dist < 0.03).mean(), np.median(dist)

    results = []
    for start_deg in range(0, 360, step_deg):
        yaw, t, fitness, median = run(np.radians(start_deg), np.zeros(2))
        T = np.eye(4)
        T[:3, :3] = rot_z(yaw)
        T[:2, 3] = t
        results.append((fitness, median, T))
    results.sort(key=lambda r: -r[0])
    return results


def count_agreeing(results, tol_deg=3.0):
    """How many starting angles ended within tol_deg of the best yaw.

    1 means only one start found this answer, so it may be luck.
    """
    best_yaw = yaw_of(results[0][2])
    count = 0
    for _, _, T in results:
        diff = (yaw_of(T) - best_yaw + np.pi) % (2 * np.pi) - np.pi   # wrap to [-pi, pi]
        if abs(np.degrees(diff)) < tol_deg:
            count += 1
    return count
