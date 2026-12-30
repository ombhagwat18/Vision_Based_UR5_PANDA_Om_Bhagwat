"""Launch the Panda and UR5 in Gazebo Fortress.

Controller spawners run in sequence. Timers delay spawning, drawing and coordination."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

# Cell layout (metres, world frame). Keep in sync with worlds/dual_arm_table.world and config/drawer.yaml.
TABLE_FRAME_XYZ = (0.40, 0.0, 0.40)       # centre of the drawing area on the table surface
PANDA_BASE_XYZ = (0.0, -0.35, 0.40)
UR5_BASE_XYZ = (0.0, 0.35, 0.40)
GZ_WORLD_NAME = 'dual_arm_world'          # <world name> in worlds/dual_arm_table.world


def load_yaml(package, relative_path):
    with open(os.path.join(get_package_share_directory(package), relative_path), 'r') as f:
        return yaml.safe_load(f)


def read_text(package, relative_path):
    with open(os.path.join(get_package_share_directory(package), relative_path), 'r') as f:
        return f.read()


def spawner(controller, robot, param_file=None):
    """Controller spawner running in the robot namespace, so --param-file finds the /<robot>/<controller> keys."""
    args = [controller, '--controller-manager', '/%s/controller_manager' % robot,
            '--controller-manager-timeout', '120']
    if param_file:
        args += ['--param-file', param_file]
    return Node(package='controller_manager', executable='spawner', namespace=robot, output='screen',
                arguments=args)


def state_publisher(robot, description):
    return Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=robot,
        output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': True}],
    )


def spawn_robot(robot):
    return Node(
        package='ros_gz_sim',
        executable='create',
        output='screen',
        arguments=['-world', GZ_WORLD_NAME, '-topic', f'/{robot}/robot_description', '-name', robot],
    )


def generate_launch_description():
    bringup = get_package_share_directory('dual_arm_bringup')
    description = get_package_share_directory('dual_arm_description')
    drawer_pkg = get_package_share_directory('panda_drawer')
    panda_controllers = os.path.join(description, 'config', 'panda_controllers.yaml')
    ur5_controllers = os.path.join(description, 'config', 'ur5_controllers.yaml')

    args = [
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo GUI (false = headless server)'),
        DeclareLaunchArgument('render_engine', default_value='ogre',
                              description='Gazebo render engine for GUI and camera: ogre (OGRE 1, works in the VM) '
                                          'or ogre2'),
        DeclareLaunchArgument('use_rviz', default_value='true', description='Start RViz'),
        DeclareLaunchArgument('start_coordinator', default_value='true',
                              description='Start the coordinator (set false to publish requests by hand)'),
        DeclareLaunchArgument('rounds', default_value='20', description='Number of coordinator rounds'),
    ]

    # Robot descriptions
    panda_description = ParameterValue(Command([
        'xacro ', os.path.join(description, 'urdf', 'panda.urdf.xacro'),
        ' base_x:=%s base_y:=%s base_z:=%s' % PANDA_BASE_XYZ]), value_type=str)
    ur5_description = ParameterValue(Command([
        'xacro ', os.path.join(description, 'urdf', 'ur5.urdf.xacro'),
        ' base_x:=%s base_y:=%s base_z:=%s' % UR5_BASE_XYZ]), value_type=str)

    # Gazebo Fortress
    # "-r" starts the simulation running, "-s" runs headless (server only).
    world_file = os.path.join(bringup, 'worlds', 'dual_arm_table.world')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('ros_gz_sim'), 'launch',
                                                   'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': ['-r -v 3 --render-engine ', LaunchConfiguration('render_engine'), ' ', world_file,
                        PythonExpression(["'' if '", LaunchConfiguration('gui'), "' == 'true' else ' -s'"])],
            'on_exit_shutdown': 'true',
        }.items())

    # Bridge Gazebo -> ROS 2: simulation clock and the UR5 wrist camera.
    gz_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                     arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                                '/ur5/camera/image_raw@sensor_msgs/msg/Image[ignition.msgs.Image',
                                '/ur5/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo'])

    panda_rsp = state_publisher('panda', panda_description)
    ur5_rsp = state_publisher('ur5', ur5_description)

    table_tf = Node(package='tf2_ros', executable='static_transform_publisher', output='log',
                    arguments=['--x', str(TABLE_FRAME_XYZ[0]), '--y', str(TABLE_FRAME_XYZ[1]),
                               '--z', str(TABLE_FRAME_XYZ[2]), '--roll', '0', '--pitch', '0', '--yaw', '0',
                               '--frame-id', 'world', '--child-frame-id', 'table'])

    spawn_panda = spawn_robot('panda')
    spawn_ur5 = spawn_robot('ur5')

    panda_jsb = spawner('joint_state_broadcaster', 'panda')
    panda_arm = spawner('panda_arm_controller', 'panda', panda_controllers)
    ur5_jsb = spawner('joint_state_broadcaster', 'ur5')
    ur5_arm = spawner('ur5_arm_controller', 'ur5', ur5_controllers)

    # MoveIt (Panda, namespace /panda)
    semantic = read_text('panda_drawer', 'config/panda.srdf')
    kinematics = load_yaml('panda_drawer', 'config/kinematics.yaml')
    joint_limits = load_yaml('panda_drawer', 'config/joint_limits.yaml')
    ompl = {
        'planning_plugin': 'ompl_interface/OMPLPlanner',
        'request_adapters': ('default_planner_request_adapters/AddTimeOptimalParameterization '
                             'default_planner_request_adapters/FixWorkspaceBounds '
                             'default_planner_request_adapters/FixStartStateBounds '
                             'default_planner_request_adapters/FixStartStateCollision '
                             'default_planner_request_adapters/FixStartStatePathConstraints'),
        'start_state_max_bounds_error': 0.1,
    }
    ompl.update(load_yaml('panda_drawer', 'config/ompl_planning.yaml'))
    planning_pipelines = {'planning_pipelines': ['ompl'], 'default_planning_pipeline': 'ompl', 'ompl': ompl}
    controllers = load_yaml('panda_drawer', 'config/moveit_controllers.yaml')

    moveit_params = [
        {'robot_description': panda_description},
        {'robot_description_semantic': semantic},
        {'robot_description_kinematics': kinematics},
        {'robot_description_planning': joint_limits},
    ]
    move_group = Node(
        package='moveit_ros_move_group', executable='move_group', namespace='panda', output='screen',
        parameters=moveit_params + [
            planning_pipelines,
            controllers,
            {'moveit_controller_manager': 'moveit_simple_controller_manager/MoveItSimpleControllerManager',
             'moveit_manage_controllers': True,
             'trajectory_execution.allowed_execution_duration_scaling': 2.0,
             'trajectory_execution.allowed_goal_duration_margin': 1.0,
             'trajectory_execution.allowed_start_tolerance': 0.05,
             'publish_planning_scene': True, 'publish_geometry_updates': True,
             'publish_state_updates': True, 'publish_transforms_updates': True,
             'use_sim_time': True}])

    drawer = Node(
        package='panda_drawer', executable='pattern_drawer_node', name='pattern_drawer', namespace='panda',
        output='screen',
        parameters=[os.path.join(drawer_pkg, 'config', 'drawer.yaml')] + moveit_params +
        [{'gz_world': GZ_WORLD_NAME, 'use_sim_time': True}])

    # UR5 vision nodes
    vision_yaml = os.path.join(get_package_share_directory('ur5_pattern_vision'), 'config', 'vision.yaml')
    observation_mover = Node(package='ur5_pattern_vision', executable='observation_mover_node', output='screen',
                             parameters=[vision_yaml])
    recognizer = Node(package='ur5_pattern_vision', executable='pattern_recognizer_node', output='screen',
                      parameters=[vision_yaml])

    # Coordinator and RViz
    coordinator = Node(
        package='pattern_coordinator', executable='coordinator_node', output='screen',
        condition=IfCondition(LaunchConfiguration('start_coordinator')),
        parameters=[os.path.join(get_package_share_directory('pattern_coordinator'), 'config', 'coordinator.yaml'),
                    {'rounds': ParameterValue(LaunchConfiguration('rounds'), value_type=int)}])
    rviz = Node(package='rviz2', executable='rviz2', output='log',
                condition=IfCondition(LaunchConfiguration('use_rviz')),
                arguments=['-d', os.path.join(bringup, 'rviz', 'dual_arm.rviz')],
                parameters=[{'use_sim_time': True}])

    def after(first, then):
        return RegisterEventHandler(OnProcessExit(target_action=first, on_exit=then))

    # Controllers are loaded one at a time: both controller managers live in the Gazebo process, and loading the
    # same controller plugin in both at the same moment fails ("no factory exists" from pluginlib).
    return LaunchDescription(args + [
        gazebo, gz_bridge, panda_rsp, ur5_rsp, table_tf, rviz,
        TimerAction(period=3.0, actions=[spawn_panda, spawn_ur5]),
        after(spawn_panda, [panda_jsb]),
        after(panda_jsb, [panda_arm]),
        after(panda_arm, [ur5_jsb, move_group, TimerAction(period=5.0, actions=[drawer])]),
        after(ur5_jsb, [ur5_arm]),
        after(ur5_arm, [observation_mover, recognizer]),
        TimerAction(period=10.0, actions=[coordinator]),
    ])
