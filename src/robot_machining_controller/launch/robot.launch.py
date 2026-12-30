import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_param_builder import ParameterBuilder
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterFile
from moveit_configs_utils import MoveItConfigsBuilder

PKG = 'robot_machining_controller'
ROBOT_MODEL = 'crx10ia_l'  # CRX-10iA/L, URDF name in fanuc_description


def driver_and_servo(context):
    """FANUC driver (ros2_control) and MoveIt Servo on the same robot model."""
    arg = LaunchConfiguration
    fanuc = get_package_share_directory('fanuc_hardware_interface')
    moveit_config = (
        MoveItConfigsBuilder(ROBOT_MODEL, package_name='fanuc_moveit_config')
        .robot_description(file_path=os.path.join(fanuc, 'robot', f'{ROBOT_MODEL}.urdf.xacro'), mappings={
            'robot_series': 'crx', 'robot_model': ROBOT_MODEL, 'prefix': '',
            'gpio_configuration': os.path.join(fanuc, 'config', 'example_gpio_config.yaml'),
            'robot_ip': arg('robot_ip').perform(context), 'use_mock': arg('use_mock').perform(context)})
        .robot_description_semantic(file_path=f'srdf/{ROBOT_MODEL}.srdf')
        .planning_pipelines(pipelines=['ompl'])  # default list includes pilz, whose config FANUC does not ship
        .to_moveit_configs())
    servo_params = {'moveit_servo': ParameterBuilder(PKG).yaml('config/servo.yaml').to_dict()}

    def spawner(*controllers):
        return Node(package='controller_manager', executable='spawner', output='screen',
                    arguments=[*controllers, '--controller-manager-timeout', '180'])
    return [
        Node(package='controller_manager', executable='ros2_control_node', output='both',
             parameters=[moveit_config.robot_description,
                         ParameterFile(os.path.join(fanuc, 'config', 'ros2_controllers.yaml'), allow_substs=True)]),
        # TF base_link -> ... -> fanuc_flange
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='both',
             parameters=[moveit_config.robot_description]),
        spawner('joint_state_broadcaster', 'joint_trajectory_controller'),
        spawner('fanuc_gpio_controller'),  # connection / robot status; separate: it cannot start on the mock
        Node(package='moveit_servo', executable='servo_node', name='servo_node', output='screen',
             parameters=[servo_params, moveit_config.robot_description, moveit_config.robot_description_semantic,
                         moveit_config.robot_description_kinematics, moveit_config.joint_limits]),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(arg('launch_rviz')), arguments=[
            '--display-config',
            os.path.join(get_package_share_directory('fanuc_crx_description'), 'rviz', 'view_crx.rviz')]),
    ]


def mock_home(context):
    """Mock only: the mock starts at all zeros, a wrist singularity where Servo does not move."""
    if LaunchConfiguration('use_mock').perform(context).lower() != 'true':
        return []
    positions = [float(a) for a in LaunchConfiguration('mock_home').perform(context).split()]
    return [Node(package=PKG, executable='mock_home', output='screen', parameters=[{'positions_deg': positions}])]


def generate_launch_description():
    """FANUC ROS 2 driver (ros2_control, joint_trajectory_controller, gpio status) + MoveIt Servo.

    use_mock:=true runs the driver's mock hardware: no robot, nothing moves. With use_mock:=false the robot must be
    in AUTO, alarms cleared, teach pendant off (FANUC driver quick start). Start follow_marker.launch.py separately.
    """
    return LaunchDescription([
        DeclareLaunchArgument('use_mock', default_value='true',
                              description='true = FANUC mock hardware; false = the real robot at robot_ip'),
        DeclareLaunchArgument('robot_ip', default_value='192.168.11.101'),
        DeclareLaunchArgument('launch_rviz', default_value='true'),
        DeclareLaunchArgument('mock_home', default_value='-50.5 25.0 -40.0 -118.0 -61.0 -13.0',
                              description='use_mock only: start joint pose J1..J6 [deg, pendant values]'),
        # variables used inside FANUC's ros2_controllers.yaml
        SetLaunchConfiguration('prefix', ''),
        SetLaunchConfiguration('gpio_config_package', 'fanuc_hardware_interface'),
        SetLaunchConfiguration('gpio_config_path', 'config/example_gpio_config.yaml'),
        OpaqueFunction(function=driver_and_servo),
        OpaqueFunction(function=mock_home),
    ])
