"""ONE launch file for every target:
  mode:=sim       Gazebo twin (headless) + Uno emulator (backend gz) + the real ros2_control plugin over a pty
  mode:=emulator  Uno emulator only (internal kinematic model) + the real plugin   -> hardware path without hardware
  mode:=real      the real Arduino on port:=/dev/ttyACM0                             -> same plugin, same YAML
Experiment config:  config:=ideal | naive | inferred      ekf:=true|false   imu:=true|false   nav:=true|false
  ideal    = signed 4096-count encoders (what tutorials assume; sim/emulator only)
  naive    = direction-less 20-slot encoders, every tick counted forward (no fix)
  inferred = direction-less 20-slot encoders + PWM-sign inference through a motor-lag model (the fix, v2)
  inferred_v1 = same, but the v1 dead-time timer rule (kept for the ablation)"""
import os, tempfile, yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction, IncludeLaunchDescription, ExecuteProcess
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def setup(ctx):
    g = lambda k: LC(k).perform(ctx)
    mode, cfg, ekf, imu, nav = g('mode'), g('config'), g('ekf') == 'true', g('imu') == 'true', g('nav') == 'true'
    x0, y0 = float(g('x0')), float(g('y0'))
    bring, desc = share('uno_nav2_bringup'), share('uno_nav2_description')
    port = g('port') if mode == 'real' else '/tmp/uno_nav2'
    enc = {'ideal': ('true', '4096', 'false', 'ideal'), 'naive': ('false', '20', 'false', 'slots20'),
           'inferred': ('false', '20', 'true', 'slots20'), 'inferred_v1': ('false', '20', 'true', 'slots20')}[cfg]
    dmodel = 'deadtime' if cfg == 'inferred_v1' else 'lag'
    xacro_args = (f" sim:={'true' if mode == 'sim' else 'false'} port:={port} encoder_signed:={enc[0]} ticks_per_rev:={enc[1]}"
                  f" direction_inference:={enc[2]} direction_model:={dmodel} startup_delay_s:={'2.0' if mode == 'real' else '0.0'} latency_log:={g('latency_log')}")
    robot_description = ParameterValue(Command(['xacro ', os.path.join(desc, 'urdf', 'uno_bot.urdf.xacro'), xacro_args]), value_type=str)

    # same controllers.yaml everywhere; only enable_odom_tf flips when the EKF owns odom->base_link
    c = yaml.safe_load(open(os.path.join(bring, 'config', 'controllers.yaml')))
    c['diff_drive_controller']['ros__parameters']['enable_odom_tf'] = not ekf
    cfile = tempfile.NamedTemporaryFile('w', suffix='_controllers.yaml', delete=False); yaml.safe_dump(c, cfile); cfile.close()

    acts = [Node(package='robot_state_publisher', executable='robot_state_publisher',
                 parameters=[{'robot_description': robot_description}], output='log'),
            Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_odom',   # odometry-only localisation
                 arguments=['--x', str(x0), '--y', str(y0), '--frame-id', 'map', '--child-frame-id', 'odom'])]
    if mode == 'sim':
        acts += [
            IncludeLaunchDescription(os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py'),
                                     launch_arguments={'gz_args': f"-s -r --headless-rendering {os.path.join(desc, 'worlds', 'room.sdf')}",
                                                       'on_exit_shutdown': 'true'}.items()),
            Node(package='ros_gz_sim', executable='create', output='log',
                 arguments=['-topic', 'robot_description', '-name', 'uno_bot', '-x', str(x0), '-y', str(y0), '-z', '0.005']),
            Node(package='ros_gz_bridge', executable='parameter_bridge', output='log', arguments=[
                '/uno/left_cmd@std_msgs/msg/Float64]gz.msgs.Double', '/uno/right_cmd@std_msgs/msg/Float64]gz.msgs.Double',
                '/uno/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
                '/uno/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                '/uno/sonar_rays@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan', '/uno/imu@sensor_msgs/msg/Imu[gz.msgs.IMU'])]
    if mode in ('sim', 'emulator'):
        acts.append(Node(package='uno_nav2_bringup', executable='uno_emulator', output='screen', parameters=[{
            'backend': 'gz' if mode == 'sim' else 'internal', 'encoder_mode': enc[3], 'x0': x0, 'y0': y0,
            'seed': int(g('seed'))}]))
    cm = [Node(package='controller_manager', executable='ros2_control_node', output='screen',
               parameters=[cfile.name], remappings=[('~/robot_description', '/robot_description')]),
          Node(package='controller_manager', executable='spawner', output='log',
               arguments=['joint_state_broadcaster', 'diff_drive_controller', 'range_sensor_broadcaster', '--param-file', cfile.name])]
    acts.append(TimerAction(period=4.0 if mode == 'sim' else 1.0, actions=cm))   # emulator pty must exist first
    if ekf:
        acts.append(Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node', output='log',
                         parameters=[os.path.join(bring, 'config', 'ekf_imu.yaml' if imu else 'ekf.yaml')]))
    if nav:
        odom_topic = '/odometry/filtered' if ekf else '/diff_drive_controller/odom'
        p = os.path.join(bring, 'config', 'nav2_params.yaml'); cmdv = [('cmd_vel', '/diff_drive_controller/cmd_vel')]
        names = ['map_server', 'planner_server', 'controller_server', 'behavior_server', 'bt_navigator']
        nav_nodes = [
            Node(package='nav2_map_server', executable='map_server', name='map_server', output='log',
                 parameters=[p, {'yaml_filename': g('map') or os.path.join(desc, 'maps', 'room.yaml')}]),
            Node(package='nav2_planner', executable='planner_server', name='planner_server', output='log', parameters=[p]),
            Node(package='nav2_controller', executable='controller_server', name='controller_server', output='log',
                 parameters=[p, {'odom_topic': odom_topic}], remappings=cmdv),
            Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server', output='log',
                 parameters=[p], remappings=cmdv),
            Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator', output='log',
                 parameters=[p, {'odom_topic': odom_topic}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                 output='log', parameters=[{'autostart': True, 'node_names': names, 'bond_timeout': 0.0}])]
        acts.append(TimerAction(period=8.0 if mode == 'sim' else 4.0, actions=nav_nodes))
    return acts


def generate_launch_description():
    A = DeclareLaunchArgument
    return LaunchDescription([
        A('mode', default_value='sim', choices=['sim', 'emulator', 'real']),
        A('config', default_value='inferred', choices=['ideal', 'naive', 'inferred', 'inferred_v1']),
        A('ekf', default_value='true'), A('imu', default_value='false'), A('nav', default_value='true'),
        A('port', default_value='/dev/ttyACM0'), A('x0', default_value='1.0'), A('y0', default_value='1.0'),
        A('map', default_value=''), A('seed', default_value='1'), A('latency_log', default_value=''),
        OpaqueFunction(function=setup)])
