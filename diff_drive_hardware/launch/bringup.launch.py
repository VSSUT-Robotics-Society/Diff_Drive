from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    TimerAction
)
from launch.substitutions import (
    LaunchConfiguration,
    Command,
    PathJoinSubstitution
)

from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue

from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    # ------------------------------------------------
    # Package paths
    # ------------------------------------------------

    description_pkg = FindPackageShare(
        'diff_drive_description'
    )

    bringup_pkg = FindPackageShare(
        'diff_drive_hardware'
    )

    # Xacro file
    xacro_file = PathJoinSubstitution([
        description_pkg,
        'urdf',
        'models',
        'robot.urdf.xacro'
    ])

    # Controller configuration
    controller_config = PathJoinSubstitution([
        bringup_pkg,
        'config',
        'diff_drive_controller.yaml'
    ])

    # ------------------------------------------------
    # Launch arguments
    # ------------------------------------------------

    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyUSB0',
        description='Arduino serial port'
    )

    # ------------------------------------------------
    # Robot description
    # ------------------------------------------------

    robot_description = ParameterValue(
        Command([
            'xacro ',
            xacro_file,
            ' mesh_path:=',
            description_pkg
        ]),
        value_type=str
    )

    # ------------------------------------------------
    # Robot State Publisher
    # ------------------------------------------------

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {
                'robot_description': robot_description
            }
        ]
    )

    # ------------------------------------------------
    # ROS 2 Control Controller Manager
    # ------------------------------------------------

    control_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        parameters=[
            controller_config
        ],
        output='screen'
    )

    # ------------------------------------------------
    # Joint State Broadcaster
    # ------------------------------------------------

    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )

    # ------------------------------------------------
    # Differential Drive Controller
    # ------------------------------------------------

    diff_drive_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'diff_drive_controller',
            '--controller-manager',
            '/controller_manager'
        ],
        output='screen'
    )


    twist_converter = Node(
        package='diff_drive_hardware',
        executable='twist_converter',
        name='twist_converter',
        output='screen'
    )

    # ------------------------------------------------
    # Arduino Interface
    # ------------------------------------------------

    arduino_interface = Node(
        package='diff_drive_hardware',
        executable='arduino_interface',
        name='arduino_interface',
        output='screen',
        parameters=[
            {
                'serial_port': LaunchConfiguration('serial_port'),
                'baud_rate': 115200
            }
        ]
    )


    # ------------------------------------------------
    # Arduino Interface
    # ------------------------------------------------

    ydlidar_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([
                FindPackageShare('ydlidar_ros2_driver'),
                'launch',
                'ydlidar_launch.py'
            ])
        ])
    )

    # ------------------------------------------------
    # Launch description
    # ------------------------------------------------

    return LaunchDescription([

        serial_port_arg,

        robot_state_publisher,

        control_node,

        # Allow controller manager time to initialize
        TimerAction(
            period=3.0,
            actions=[
                joint_state_broadcaster_spawner
            ]
        ),

        # Start drive controller after broadcaster
        TimerAction(
            period=5.0,
            actions=[
                diff_drive_controller_spawner
            ]
        ),

        arduino_interface,
        twist_converter,
        ydlidar_launch

    ])