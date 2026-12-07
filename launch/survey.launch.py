import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

package_name = 'rov_survey'


def generate_launch_description():
    use_sim_time = {'use_sim_time': True}

    controller = Node(
        package=package_name, executable='controller.py', name='controller',
        output='screen',
        parameters=[use_sim_time],
    )

    depth_hold = Node(
        package=package_name, executable='depth_hold.py', name='depth_controller',
        output='screen',
        parameters=[use_sim_time],
    )

    allocator = Node(
        package=package_name, executable='thruster_allocation.py', name='thruster_allocator',
        output='screen',
        parameters=[use_sim_time],
    )

    los_planner = Node(
        package=package_name, executable='LOS_planner.py', name='los_planner',
        output='screen',
        parameters=[use_sim_time],
    )

    mission_planer = Node(
        package=package_name, executable='mission_planer.py', name='mission_planer',
        output='screen',
        parameters=[use_sim_time],
    )

    path_follower = Node(
        package=package_name, executable='path_follower.py', name='path_follower',
        output='screen',
        parameters=[use_sim_time],
    )

    object_detection = Node(
        package=package_name, executable='object_detection.py', name='object_detection',
        output='screen',
        parameters=[use_sim_time],
    )

    planer = Node(
        package=package_name, executable='planer.py', name='planer',
        output='screen',
        parameters=[use_sim_time],
    )

    a_star = Node(
        package=package_name, executable='a_star.py', name='a_star',
        output='screen',
        parameters=[use_sim_time],
    )

    # ekf = Node(
    #     package='robot_localization', executable='ekf_node', name='ekf_filter_node',
    #     output='screen',
    #     parameters=[os.path.join(get_package_share_directory(package_name), 'config', 'ekf.yaml'),
    #                 use_sim_time],
    #     remappings=[('/odometry/filtered', '/ekf/odometry')]
    # )


    ekf = Node(
        package=package_name, executable='ekf.py', name='ekf',
        output='screen',
        parameters=[use_sim_time],
    )


    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(get_package_share_directory(package_name), 'rviz', 'survey.rviz')],
        parameters=[use_sim_time],
    )

    return LaunchDescription([controller, depth_hold, allocator, path_follower,
                              object_detection, a_star, planer, ekf, rviz])