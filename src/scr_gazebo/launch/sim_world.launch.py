"""Start Gazebo with the TurtleBot3 world and our scr_burger robot.

Replaces `turtlebot3_gazebo turtlebot3_world.launch.py` so that we don't have to patch
the upstream TurtleBot3 sources. Differences from upstream:
  - Render engine is a launch argument (default: ogre). Ogre2 cannot run on our UTM VM
    (OpenGL 2.1 via virgl), see docs/debugging/001-slam-map-quality.md.
  - Spawns models/scr_burger (3-row LiDAR workaround) instead of turtlebot3_burger.
  - Does not depend on the TURTLEBOT3_MODEL environment variable.
  - ugv02_mode argument (`robot up`, scripts/robot): hides Gazebo's own robot interface from ROS by renaming
    cmd_vel -> /sim/cmd_vel, odom -> /sim/odom, tf -> /sim/tf. Only scripts/fake_esp32.py talks to them,
    so the robot moves through our ugv02_bridge, and /odom + odom->base_footprint TF come only from
    the bridge -- exactly like the real UGV02.
World, meshes, URDF and bridge config are reused from turtlebot3_gazebo.
  - robot argument (12-07): burger (default, old) | ugv02 = NERI body (models/scr_ugv02, TF from
    scr_description/urdf/ugv02.urdf.xacro: base_footprint -> base_link -> laser, LiDAR rotated 180 deg).
    sim/robot uses ugv02 when WORLD= is set.
"""
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription,
                            OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('scr_gazebo')
    tb3 = get_package_share_directory('turtlebot3_gazebo')
    ros_gz_sim = get_package_share_directory('ros_gz_sim')

    use_sim_time = LaunchConfiguration('use_sim_time')
    render_engine = LaunchConfiguration('render_engine')
    world = LaunchConfiguration('world')
    gui = LaunchConfiguration('gui')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')

    declare_args = [
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='gz render engine (ogre2 crashes on our UTM VM)'),
        DeclareLaunchArgument('world',
                              default_value=os.path.join(tb3, 'worlds', 'turtlebot3_world.world')),
        DeclareLaunchArgument('gui', default_value='true', description='Start the Gazebo GUI'),
        DeclareLaunchArgument('x_pose', default_value='-2.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.5'),
        DeclareLaunchArgument('robot', default_value='burger',
                              description='burger (TurtleBot3) | ugv02 (NERI body, models/scr_ugv02)'),
        DeclareLaunchArgument('ugv02_mode', default_value='false',
                              description='true: Gazebo cmd_vel/odom/tf renamed to /sim/*, '
                                          'robot driven only via ugv02_bridge + fake_esp32'),
    ]

    # Resource paths must be set before Gazebo starts.
    #   turtlebot3_gazebo/models : world assets + turtlebot3_common meshes used by scr_burger
    #   scr_gazebo/models        : our robot model
    resource_paths = [
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(tb3, 'models')),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(pkg, 'models')),
    ]

    gz_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -s -v2 --render-engine ', render_engine, ' ', world],
            'on_exit_shutdown': 'true',
        }.items(),
    )

    gz_client = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-g -v2 --render-engine ', render_engine],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=IfCondition(gui),
    )

    def make_robot(context):
        """robot 인자에 따라 TF 설계도(URDF)와 Gazebo 모델을 고름 (12-07)"""
        which = LaunchConfiguration('robot').perform(context).lower()
        if which == 'ugv02':
            import xacro
            urdf = os.path.join(get_package_share_directory('scr_description'), 'urdf', 'ugv02.urdf.xacro')
            robot_description = xacro.process_file(urdf).toxml()
            model, name = os.path.join(pkg, 'models', 'scr_ugv02', 'model.sdf'), 'ugv02'
        else:
            with open(os.path.join(tb3, 'urdf', 'turtlebot3_burger.urdf'), 'r') as f:
                robot_description = f.read()
            model, name = os.path.join(pkg, 'models', 'scr_burger', 'model.sdf'), 'burger'
        return [
            Node(package='robot_state_publisher', executable='robot_state_publisher', name='robot_state_publisher',
                 output='screen', parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_description}]),
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-name', name, '-file', model, '-x', x_pose.perform(context), '-y', y_pose.perform(context), '-z', '0.01']),
        ]

    robot_nodes = OpaqueFunction(function=make_robot)

    # Same topics as upstream burger (clock, joint_states, odom, tf, cmd_vel[TwistStamped], imu, scan).
    def make_bridge(context):
        config = os.path.join(tb3, 'params', 'turtlebot3_burger_bridge.yaml')
        if LaunchConfiguration('ugv02_mode').perform(context).lower() in ('true', '1'):
            # UGV02 mode: same config, only the ROS names of these entries change.
            with open(config, 'r') as f:
                entries = yaml.safe_load(f)
            # 12-14: imu 도 숨김. 브리지(v6)가 /imu 를 내므로 Gazebo IMU 와 겹쳤음. fake_esp32 가 /sim/imu 를 자이로로 씀
            renames = {'cmd_vel': '/sim/cmd_vel', 'odom': '/sim/odom', 'tf': '/sim/tf', 'imu': '/sim/imu'}
            for name, new_name in renames.items():
                hits = [e for e in entries if e.get('ros_topic_name', '').lstrip('/') == name]
                if len(hits) != 1:
                    raise RuntimeError(f'expected exactly one "{name}" entry in {config}, found {len(hits)}')
                hits[0]['ros_topic_name'] = new_name
            config = os.path.join(tempfile.gettempdir(), 'scr_gz_bridge_ugv02_mode.yaml')
            with open(config, 'w') as f:
                yaml.safe_dump(entries, f)
        return [Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            arguments=['--ros-args', '-p', 'config_file:=' + config],
            output='screen',
        )]

    bridge = OpaqueFunction(function=make_bridge)

    return LaunchDescription(
        declare_args + resource_paths + [gz_server, gz_client, robot_nodes, bridge]
    )
