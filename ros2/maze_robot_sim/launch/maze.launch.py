"""Open the maze, add the robot, and start the maze logic.

ros2 launch maze_robot_sim maze.launch.py [gui:=false] [maze:=maze1]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

CELL = 0.40


def start_pose(path):
    """Find 'S' in the text maze and face the way that keeps a wall on the right."""
    with open(path) as f:
        grid = [line.rstrip('\n') for line in f if line.strip()]
    for r, row in enumerate(grid):
        c = row.find('S')
        if c >= 0:
            yaw = 0.0 if row[c + 1] != '#' else 1.5708
            return c * CELL / 2, (len(grid) - 1 - r) * CELL / 2, yaw
    raise RuntimeError(f'No start (S) in {path}')


def setup(context):
    share = get_package_share_directory('maze_robot_sim')
    maze = LaunchConfiguration('maze').perform(context)
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    world = os.path.join(share, 'worlds', maze + '.sdf')
    x, y, yaw = start_pose(os.path.join(share, 'maze', maze + '.txt'))
    options = '-r ' if gui else '-r -s --headless-rendering '

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': options + world, 'on_exit_shutdown': 'true'}.items())
    robot = Node(package='ros_gz_sim', executable='create', output='screen', arguments=[
        '-world', 'maze', '-file', os.path.join(share, 'models', 'maze_robot', 'model.sdf'), '-name', 'maze_robot',
        '-x', str(x), '-y', str(y), '-z', '0.002', '-Y', str(yaw)])
    sensors = [f'/ultrasonic/{s}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'
               for s in ('front', 'left', 'right', 'back')]
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen', arguments=[
        '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        '/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
        '/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts', *sensors])
    logic = Node(package='maze_robot_sim', executable='maze_node', output='screen',
                 parameters=[{'use_sim_time': True}])
    # Wait a little before driving, so there is time to look at the robot.
    delay = float(LaunchConfiguration('delay').perform(context))
    return [gazebo, bridge, robot, TimerAction(period=delay, actions=[logic])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo window'),
        DeclareLaunchArgument('maze', default_value='maze1', description='Name of the maze'),
        DeclareLaunchArgument('delay', default_value='8.0', description='Seconds before the robot starts'),
        OpaqueFunction(function=setup),
    ])
