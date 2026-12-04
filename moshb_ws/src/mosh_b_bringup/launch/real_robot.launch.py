"""Start the real MoSH-B."""
import glob
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

import xacro

UART = ['/dev/mosh_b_arduino', '/dev/serial0', '/dev/ttyAMA0']
USB = ['/dev/ttyUSB0', '/dev/ttyACM0']
# The MS200 lidar's USB adapter (CH9102, 1a86:55d4) shows up as /dev/ttyACM0 and
# /dev/serial/by-id/usb-1a86_USB_Single_Serial_*: never take it for the Nano.
LIDAR = ['/dev/mosh_b_lidar'] + glob.glob('/dev/serial/by-id/*USB_Single_Serial*')

def find_device():
    lidar = {os.path.realpath(p) for p in LIDAR if os.path.exists(p)}
    for p in UART + sorted(glob.glob('/dev/serial/by-id/*')) + USB:
        if os.path.exists(p) and os.path.realpath(p) not in lidar:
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
    actions = [LogInfo(msg=f'MoSH-B Nano on {device} ({how})'), rsp, control,
               RegisterEventHandler(OnProcessStart(target_action=control, on_start=[jsb, ddc]))]
    return actions + lidar(context, device)

def lidar(context, nano_device):
    """Oradar MS200 on USB: /scan in lidar_link. Skipped, with a message, if it can't start."""
    if LaunchConfiguration('lidar').perform(context).lower() not in ('true', '1'):
        return []
    port = LaunchConfiguration('lidar_port').perform(context)
    nano = os.path.realpath(nano_device)
    if port == 'auto':
        # the udev name if the rule is installed, else the MS200's adapter, else any USB serial port but the Nano's
        found = [p for p in LIDAR + sorted(glob.glob('/dev/ttyACM*')) + sorted(glob.glob('/dev/ttyUSB*'))
                 if os.path.exists(p) and os.path.realpath(p) != nano]
        if not found:
            return [LogInfo(msg='Lidar: no USB serial port besides the Nano\'s, no /scan. Is the lidar plugged in?')]
        port = found[0]
    if not os.path.exists(port):
        return [LogInfo(msg=f'Lidar: {port} not found, no /scan. Install 99-mosh-b.rules, or give lidar_port:=...')]
    if os.path.realpath(port) == nano:
        return [LogInfo(msg=f'Lidar: {port} is the Nano\'s port, no /scan. Give lidar_port:=...')]
    try:
        get_package_share_directory('oradar_lidar')
    except PackageNotFoundError:
        return [LogInfo(msg='Lidar: oradar_lidar (MS200 driver) is not built or not sourced, no /scan. '
                            'source ~/ros2_ws/install/setup.bash before this workspace.')]
    # The driver's own launch publishes MS200/scan in laser_frame plus its own base_link->laser_frame TF;
    # here it uses /scan and the URDF's lidar_link instead (robot_state_publisher gives the TF).
    return [LogInfo(msg=f'Lidar (MS200) on {port}'),
            Node(package='oradar_lidar', executable='oradar_scan', name='ms200', output='screen',
                 parameters=[{'device_model': 'MS200', 'port_name': port, 'baudrate': 230400,
                              'frame_id': 'lidar_link', 'scan_topic': 'scan',
                              'angle_min': 0.0, 'angle_max': 360.0, 'range_min': 0.05, 'range_max': 20.0,
                              'clockwise': False, 'motor_speed': 10}])]

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('device', default_value='auto',
                              description='Serial device of the Nano, or auto (Pi UART first, then USB)'),
        DeclareLaunchArgument('lidar', default_value='true', description='Start the Oradar MS200 lidar (/scan)'),
        DeclareLaunchArgument('lidar_port', default_value='auto',
                              description='Serial device of the lidar, or auto (/dev/mosh_b_lidar from the udev rule in '
                                          'config/99-mosh-b.rules, else the MS200 adapter / first ttyACM or ttyUSB '
                                          'that is not the Nano)'),
        OpaqueFunction(function=setup),
    ])
