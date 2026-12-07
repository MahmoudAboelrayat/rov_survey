import os
import subprocess
import tempfile
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import (ExecuteProcess, TimerAction, SetEnvironmentVariable, DeclareLaunchArgument,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

WORLD_NAME = 'bluerov2_ping'      # world name from /world/<name>/...
MODEL = 'bluerov2_heavy'          # vehicle model name
N_THRUSTERS = 8

IMU = f'/world/{WORLD_NAME}/model/{MODEL}/link/base_link/sensor/imu_sensor/imu'
POSE = f'/world/{WORLD_NAME}/pose/info'
SONAR = '/ping_link/sensor/sonar'
ODOMETRY = f'/model/{MODEL}/odometry'
OCEAN_CURRENT = '/ocean_current'


def generate_launch_description():
    pkg = get_package_share_directory('rov_survey')
    bluerov = get_package_share_directory('bluerov2_gz')
    ardupilot_gz = get_package_prefix('ardupilot_gazebo')

    resource_path = ':'.join([
        os.path.join(pkg, 'worlds'),
        os.path.join(pkg, 'models'),
        os.path.join(bluerov, 'worlds'),
    ])
    rov_survey_prefix = get_package_prefix('rov_survey')
    plugin_path = ':'.join([
        os.path.join(ardupilot_gz, 'lib', 'ardupilot_gazebo'),
        os.path.join(rov_survey_prefix, 'lib', 'rov_survey'),   
    ])

    def start_gazebo(context):
        world = os.path.join(pkg, 'worlds', LaunchConfiguration('world').perform(context))
        actions = []

        if LaunchConfiguration('random_obstacles').perform(context).lower() in ('true', '1'):
            # fresh random obstacle layout in a temp world, deleted when the launch shuts down
            fd, tmp_world = tempfile.mkstemp(prefix='rov_survey_', suffix='.world')
            os.close(fd)
            cmd = [os.path.join(rov_survey_prefix, 'lib', 'rov_survey', 'random_obstacles.py'),
                   '--input', world, '--output', tmp_world,
                   '--n', LaunchConfiguration('n_obstacles').perform(context)]
            seed = LaunchConfiguration('obstacle_seed').perform(context)
            if seed:
                cmd += ['--seed', seed]
            subprocess.run(cmd, check=True)
            world = tmp_world

            def remove_world(_context):
                if os.path.exists(tmp_world):
                    os.remove(tmp_world)
                    print(f'[gazebo_world] removed {tmp_world}')
            actions.append(RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=remove_world)])))

        actions.append(ExecuteProcess(
            cmd=['gz', 'sim', '-v', '3', '-r', world],
            output='screen',
            additional_env={'GZ_VERSION': 'harmonic',
                            'GZ_SIM_RESOURCE_PATH': resource_path,
                            'GZ_SIM_SYSTEM_PLUGIN_PATH': plugin_path},
        ))
        return actions

    bridge_args = [
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        f'{SONAR}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        f'{IMU}@sensor_msgs/msg/Imu[gz.msgs.IMU',
        f'{POSE}@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        f'{ODOMETRY}@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        f'{OCEAN_CURRENT}@geometry_msgs/msg/Vector3]gz.msgs.Vector3d'
    ] + [
        f'/model/{MODEL}/joint/thruster{i}_joint/cmd_thrust'
        '@std_msgs/msg/Float64]gz.msgs.Double'
        for i in range(1, N_THRUSTERS + 1)
    ]

    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge',
                  arguments=bridge_args, output='screen',
                  remappings=[
                        (IMU, '/imu'),
                        (SONAR, '/sonar'),
                        (POSE, '/ground_truth/poses'),
                        (ODOMETRY, '/odometry')
                    ] + [
                        (f'/model/{MODEL}/joint/thruster{i}_joint/cmd_thrust',
                        f'/thruster{i}/cmd')  for i in range(1, N_THRUSTERS + 1)
                    ],
                  parameters=[{'use_sim_time': True}])

    odom_to_depth = Node(
        package='rov_survey',
        executable='odom_to_depth.py',
        name='odom_to_depth',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )
    world_to_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_odom',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'world', '--child-frame-id', 'odom'],
        parameters=[{'use_sim_time': True}]
    )

    base_to_imu = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu',
        arguments=['--x', '0', '--y', '0', '--z', '0',
                   '--roll', '3.142', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'imu_link'],
        parameters=[{'use_sim_time': True}]
    )

    base_to_dvl = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_dvl',
        arguments=['--x', '-0.05', '--y', '0', '--z', '-0.13',
                   '--roll', '0', '--pitch', '3.14159', '--yaw', '0',
                   '--frame-id', 'base_link', '--child-frame-id', 'bluerov2_heavy/dvl_link/dvl'],
        parameters=[{'use_sim_time': True}]
    )

    imu_cov = Node(
        package='rov_survey',
        executable='imu_covariance.py',
        name='imu_covariance',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    odom_tf = Node(
        package='rov_survey',
        executable='odom_tf.py',
        name='odom_tf',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([DeclareLaunchArgument('world', default_value='survey.world',
                                                    description='base world file in rov_survey/worlds'),
                              DeclareLaunchArgument('random_obstacles', default_value='true',
                                                    description='replace the obstacles with a random layout'),
                              DeclareLaunchArgument('n_obstacles', default_value='4'),
                              DeclareLaunchArgument('obstacle_seed', default_value='',
                                                    description='empty = new layout every launch'),
                              SetEnvironmentVariable('GZ_IP', '127.0.0.1'),
                              OpaqueFunction(function=start_gazebo),
                              odom_to_depth, world_to_odom, odom_tf, imu_cov,
                              base_to_imu, base_to_dvl,
                              TimerAction(period=5.0, actions=[bridge])])