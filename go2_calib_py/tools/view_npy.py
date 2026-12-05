import sys
import numpy as np
import open3d as o3d

pts = np.load(sys.argv[1]).astype(np.float64)       # load the .npy file

# Color by height: low points bluish, high points reddish
z = pts[:, 2]
t = (z - np.percentile(z, 1)) / (np.percentile(z, 99) - np.percentile(z, 1))
t = np.clip(t, 0, 1)
colors = np.stack([t, 0.3 * np.ones_like(t), 1 - t], axis=1)

cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
cloud.colors = o3d.utility.Vector3dVector(colors)

# Axes at the origin: red = x, green = y, blue = z (same as RViz2)
axes = o3d.geometry.TriangleMesh.create_coordinate_frame(size=0.5)

o3d.visualization.draw_geometries([cloud, axes], window_name=sys.argv[1])
