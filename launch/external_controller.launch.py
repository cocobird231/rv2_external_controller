"""
Launch file for the rv2_external_controller package.

Starts ExternalControllerNode inside a multi-threaded composable-node container
(component_container_mt).  Node parameters are loaded from a YAML config file
and may be selectively overridden via launch arguments.

Launch arguments:
  config_file       - Path to the ROS 2 parameter YAML file.
                      Defaults to config/external_controller.yaml in the package.
  external_host_ip  - IDClient server IP or hostname (overrides config file when set).
  external_port     - IDClient server TCP port (overrides config file when set).
  external_id       - Device ID used to register with the IDClient server
                      (overrides config file when set).

Example:
  ros2 launch rv2_external_controller external_controller.launch.py \\
      external_host_ip:=192.168.1.100 external_port:=8080 external_id:=ctrl0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def launch_setup(context, *args, **kwargs):
    config_file      = LaunchConfiguration('config_file').perform(context)
    external_host_ip = LaunchConfiguration('external_host_ip').perform(context)
    external_port    = LaunchConfiguration('external_port').perform(context)
    external_id      = LaunchConfiguration('external_id').perform(context)

    # Start with the YAML file; only override params that were explicitly set
    # (non-empty) so the config file values are never silently clobbered.
    parameters = [config_file]
    overrides = {}
    if external_host_ip:
        overrides['external_host_ip'] = external_host_ip
    if external_port:
        overrides['external_port'] = external_port
    if external_id:
        overrides['external_id'] = external_id
    if overrides:
        parameters.append(overrides)

    container = ComposableNodeContainer(
        name='external_controller_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='rv2_external_controller',
                plugin='ExternalControllerNode',
                name='external_controller',
                parameters=parameters,
            ),
        ],
        output='screen',
    )

    return [container]


def generate_launch_description():
    # ── Launch argument declarations ──────────────────────────────────────────
    args = [
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('rv2_external_controller'),
                'config',
                'external_controller.yaml',
            ]),
            description='Path to ExternalControllerNode ROS 2 parameter YAML file'),
        DeclareLaunchArgument(
            'external_host_ip',
            default_value='',
            description='IDClient server IP or hostname (overrides config file)'),
        DeclareLaunchArgument(
            'external_port',
            default_value='',
            description='IDClient server port (overrides config file)'),
        DeclareLaunchArgument(
            'external_id',
            default_value='',
            description='This client\'s registered ID (overrides config file)'),
    ]

    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
