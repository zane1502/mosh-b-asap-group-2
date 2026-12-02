"""Start the real MoSH-B."""
import glob
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

import xacro

UART = ['/dev/mosh_b_arduino', '/dev/serial0', '/dev/ttyAMA0']
USB = ['/dev/ttyUSB0', '/dev/ttyACM0']

def find_device():
    for p in UART + sorted(glob.glob('/dev/serial/by-id/*')) + USB:
        if os.path.exists(p):
            return p
    return None

def setup(context):
    device = LaunchConfiguration('device').perform(context)
    how = 'given'
    if device == 'auto':
        device, how = find_device(), 'auto'
        if device is None:
            raise RuntimeError('device:=auto found no serial port (UART: /dev/serial0; USB: /dev/ttyUSB0). '
                               'Is the Nano connected, and the Pi UART enabled? Or give device:=...')
    xacro_file = os.path.join(FindPackageShare('mosh_b_description').perform(context), 'urdf', 'mosh_b.urdf.xacro')
    controllers = PathJoinSubstitution([FindPackageShare('mosh_b_bringup'), 'config', 'mosh_b_real_controllers.yaml'])
    robot_description = xacro.process_file(xacro_file, mappings={'hardware': 'real', 'device': device}).toxml()

    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
               parameters=[{'robot_description': robot_description}])

    # controller_manager reads the robot description from the /robot_description topic (robot_state_publisher).
    control = Node(package='controller_manager', executable='ros2_control_node', output='screen',
                   parameters=[controllers],
                   remappings=[('~/robot_description', '/robot_description')])

    # --param-file: give each controller its parameters explicitly.
    jsb = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['joint_state_broadcaster', '--switch-timeout', '30', '--param-file', controllers])
    ddc = Node(package='controller_manager', executable='spawner', output='screen',
               arguments=['diff_drive_controller', '--switch-timeout', '30', '--param-file', controllers,
                          '--controller-ros-args',
                          '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom'])
    return [LogInfo(msg=f'MoSH-B Nano on {device} ({how})'), rsp, control,
            RegisterEventHandler(OnProcessStart(target_action=control, on_start=[jsb, ddc]))]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='auto',
                              description='Serial device of the Nano, or auto (Pi UART first, then USB)'),
        OpaqueFunction(function=setup),
    ])
