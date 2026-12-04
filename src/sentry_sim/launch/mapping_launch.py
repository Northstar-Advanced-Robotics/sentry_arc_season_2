from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    mapping_arg = DeclareLaunchArgument(
        'mapping',
        default_value='true',
        description='Set true to build a new map, false to localize in map_file.'
    )
    map_file_arg = DeclareLaunchArgument(
        'map_file',
        default_value='/ws/.mm',
        description='Absolute path to .mm map file (required when mapping:=false).'
    )

    mapping = LaunchConfiguration('mapping')
    map_file = LaunchConfiguration('map_file')

    sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('sentry_sim'),
                'launch',
                'robot_launch.py'
            ])
        )
    )

    mola_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mola_lidar_odometry'),
                'ros2-launchs',
                'ros2-lidar-odometry.launch.py'
            ])
        ),
        launch_arguments={
            'lidar_topic_name': '/livox_mid360/points/point_cloud',
            'mola_tf_base_link': 'base_link',
            'use_imu_for_lio': 'False',
            'publish_localization_following_rep105': 'False',
            'use_mola_gui': 'True',
            'use_sim_time': 'True',
            # Convert 'true'/'false' into MOLA's expected 'True'/'False'
            'start_mapping_enabled': PythonExpression([
                "'True' if '", mapping, "'.lower() == 'true' else 'False'"
            ]),
            'mola_initial_map_mm_file': map_file,
        }.items()
    )

    # Delay MOLA by 3 seconds so Webots /clock and /tf_static are ready first
    delayed_mola = TimerAction(period=3.0, actions=[mola_launch])

    return LaunchDescription([
        mapping_arg,
        map_file_arg,
        sim_launch,
        delayed_mola,
    ])
