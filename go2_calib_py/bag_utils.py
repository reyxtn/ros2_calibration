"""Helpers to read point clouds and depth images from a rosbag."""
import os
import numpy as np
import rosbag2_py
import warnings
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2, Image, CameraInfo
from sensor_msgs_py import point_cloud2

DEFAULT_BAG = os.path.expanduser('~/go2/rosbag')


def open_reader(topics=None, bag=DEFAULT_BAG):
    """Open a bag. If topics is given, only read those topics."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    if topics:
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
    return reader


def bag_start(bag=DEFAULT_BAG):
    """Time stamp (ns) of the first message, used as second 0."""
    _, _, t = open_reader(bag=bag).read_next()
    return t


def read_messages(topics, t_from, t_to, bag=DEFAULT_BAG):
    """Give back (topic, raw data) one by one for messages between t_from and t_to seconds."""
    t0 = bag_start(bag)
    reader = open_reader(topics, bag)
    while reader.has_next():
        topic, data, t = reader.read_next()
        sec = (t - t0) / 1e9
        if sec < t_from:
            continue          # too early, skip
        if sec > t_to:
            break             # past the window, stop
        yield topic, data


def read_cloud(topic, t_from, t_to, bag=DEFAULT_BAG):
    """All points of a PointCloud2 topic in a time window -> ((N, 3) array, frame count)."""
    frames = []
    for _, data in read_messages([topic], t_from, t_to, bag):
        msg = deserialize_message(data, PointCloud2)
        frames.append(point_cloud2.read_points_numpy(
            msg, field_names=('x', 'y', 'z'), skip_nans=True))
    return np.vstack(frames), len(frames)


def read_depth_cloud(t_from, t_to, bag=DEFAULT_BAG, max_depth=4.0,
                     image_topic='/camera/depth/image_rect_raw',
                     info_topic='/camera/depth/camera_info'):
    """Median depth image in a time window -> ((N, 3) points in camera_link, frame count)."""
    frames, K = [], None
    for topic, data in read_messages([image_topic, info_topic], t_from, t_to, bag):
        if topic == info_topic and K is None:
            K = np.array(deserialize_message(data, CameraInfo).k).reshape(3, 3)
        elif topic == image_topic:
            msg = deserialize_message(data, Image)
            frames.append(np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.width))

    # Median over time per pixel; 0 means "no measurement"
    stack = np.stack(frames).astype(float)
    stack[stack == 0] = np.nan
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        depth = np.nanmedian(stack, axis=0) / 1000.0        # mm -> m

    # Pixels -> optical frame (z forward, x right, y down)
    h, w = depth.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    z = depth
    x = (u - K[0, 2]) * z / K[0, 0]
    y = (v - K[1, 2]) * z / K[1, 1]
    opt = np.stack([x, y, z], axis=-1).reshape(-1, 3)
    opt = opt[np.isfinite(opt[:, 2]) & (opt[:, 2] > 0.1) & (opt[:, 2] < max_depth)]

    # Optical frame -> camera_link (x forward, y left, z up)
    return np.stack([opt[:, 2], -opt[:, 0], -opt[:, 1]], axis=1), len(frames)

