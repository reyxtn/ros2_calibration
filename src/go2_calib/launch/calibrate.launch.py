"""Starts all go2_calib nodes in one multi-threaded container."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

NODES = [
    ('imu_calib', 'go2_calib::ImuCalibNode'),
    ('floor_calib', 'go2_calib::FloorCalibNode'),
    ('motion_calib', 'go2_calib::MotionCalibNode'),
    ('depth_to_cloud', 'go2_calib::DepthToCloudNode'),
    ('l1_calib', 'go2_calib::CloudPairCalibNode'),
    ('depth_calib', 'go2_calib::CloudPairCalibNode'),
]


def make_container(context):
    """
    Builds the container once the launch arguments are known.

    Args:
        context: launch context with the argument values.
    Returns:
        actions: the container to start.
    """
    params_file = LaunchConfiguration('params_file').perform(context)
    result_dir = os.path.expanduser(LaunchConfiguration('result_dir').perform(context))
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'
    use_previous = LaunchConfiguration('use_previous').perform(context).lower() == 'true'
    camera_tf_child = LaunchConfiguration('camera_tf_child').perform(context)

    nodes = []
    for name, plugin in NODES:
        parameters = [params_file]
        previous = os.path.join(result_dir, name + '.yaml')
        if use_previous and os.path.isfile(previous):
            parameters.append(previous)
        overrides = {'use_sim_time': use_sim_time, 'output_dir': result_dir}
        if name == 'depth_calib':
            overrides['tf_child_frame'] = camera_tf_child
        parameters.append(overrides)
        nodes.append(ComposableNode(
            package='go2_calib', plugin=plugin, name=name, parameters=parameters))

    return [ComposableNodeContainer(
        name='go2_calib',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=nodes,
        output='screen',
    )]


def generate_launch_description():
    default_params = os.path.join(get_package_share_directory('go2_calib'), 'config', 'params.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params,
                              description='Parameter file for all nodes.'),
        DeclareLaunchArgument('result_dir', default_value='~/.go2_calib',
                              description='Folder for result files.'),
        DeclareLaunchArgument('use_previous', default_value='true',
                              description='Start from the last saved results.'),
        DeclareLaunchArgument('use_sim_time', default_value='false',
                              description='Use the bag clock during replay.'),
        DeclareLaunchArgument('camera_tf_child', default_value='camera_link',
                              description='Frame the camera link is published to.'),
        OpaqueFunction(function=make_container),
    ])
