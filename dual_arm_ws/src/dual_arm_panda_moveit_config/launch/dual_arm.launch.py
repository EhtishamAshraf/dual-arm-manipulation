"""Launch dual-arm Panda in Gazebo Sim with ros2_control and MoveIt."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder
from launch.actions import TimerAction

def controller_spawner(controller_name, controllers_yaml, use_sim_time):
    """Create a ros2_control controller spawner node."""
    return Node(
        package="controller_manager",
        executable="spawner",
        output="screen",
        arguments=[
            controller_name,
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
            "--param-file",
            controllers_yaml,
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )


def generate_launch_description():
    """Generate Gazebo, ros2_control, MoveIt, and RViz launch description."""
    use_sim_time = LaunchConfiguration("use_sim_time")
    gz_args = LaunchConfiguration("gz_args")

    moveit_config_pkg = "dual_arm_panda_moveit_config"
    moveit_config_pkg_path = get_package_share_directory(moveit_config_pkg)

    # Rod for co-manipulation:
    support_block_sdf = PathJoinSubstitution([
        FindPackageShare("panda_description"),
        "models",
        "support_block",
        "model.sdf",
    ])
    bar_sdf = PathJoinSubstitution([
        FindPackageShare("panda_description"),
        "models",
        "cooperative_bar",
        "model.sdf",
    ])

    # ros2 controllers yaml file
    ros2_controllers_yaml = os.path.join(
        get_package_share_directory("dual_arm_panda_moveit_config"),
        "config",
        "ros2_controllers.yaml",
    )

    # Build the MoveIt configuration for the dual Panda setup
    moveit_config = (
        MoveItConfigsBuilder("dual_arm_panda", package_name="dual_arm_panda_moveit_config")
        .robot_description(
            file_path="config/panda.urdf.xacro",
            mappings={
                "robot_controllers": ros2_controllers_yaml,
            },
        )
        .robot_description_semantic(file_path="config/panda.srdf")
        .trajectory_execution(file_path="config/moveit_controllers.yaml")
        .planning_pipelines(pipelines=["ompl"])
        .to_moveit_configs()
    )

    # Start Gazebo Simulation.
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("ros_gz_sim"),
                    "launch",
                    "gz_sim.launch.py",
                ]
            )
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    # Robot State Publisher Node
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        name="robot_state_publisher",
        output="screen",
        parameters=[
            moveit_config.robot_description,
            {"use_sim_time": use_sim_time},
        ],
    )

    # Spawn robot into Gazebo
    spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "dual_panda",
            "-allow_renaming",
            "true",
        ],
    )

    # Bridge node for ROS-Gazebo communication
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="ros_gz_bridge",
        output="screen",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
        ],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    # Controllers:
    joint_state_broadcaster_spawner = controller_spawner(
        "joint_state_broadcaster",
        ros2_controllers_yaml,
        use_sim_time,
    )

    left_arm_controller_spawner = controller_spawner(
        "left_arm_controller",
        ros2_controllers_yaml,
        use_sim_time,
    )

    right_arm_controller_spawner = controller_spawner(
        "right_arm_controller",
        ros2_controllers_yaml,
        use_sim_time,
    )
    
    left_hand_controller_spawner = controller_spawner(
        "left_hand_controller",
        ros2_controllers_yaml,
        use_sim_time,
    )

    right_hand_controller_spawner = controller_spawner(
        "right_hand_controller",
        ros2_controllers_yaml,
        use_sim_time,
    )

    move_group_node = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
        ],
    )

    # Rviz 
    rviz_config = os.path.join(
        moveit_config_pkg_path,
        "launch",
        "moveit.rviz",
    )

    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", rviz_config],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            {"use_sim_time": use_sim_time},
        ],
    )
    
    # Add the Rod in the simulation for co-manipulation:
    spawn_support_block = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-file", support_block_sdf,
            "-name", "support_block",
            "-x", "0.63",
            "-y", "0.0",
            "-z", "0.05",
            "-R", "0.0",
            "-P", "0.0",
            "-Y", "0.0",
        ],
    )
    spawn_cooperative_bar = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-file", bar_sdf,
            "-name", "cooperative_bar",
            "-x", "0.63",
            "-y", "0.0",
            "-z", "0.10",
            "-R", "0.0",
            "-P", "0.0",
            "-Y", "0.0",
        ],
    )
    
    # Demo node
    dual_arm_demo_node = Node(
        package="panda_control",
        executable="dual_arm_demo",
        name="dual_arm_demo",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": use_sim_time},
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="true",
                description="Use Gazebo simulation clock.",
            ),
            DeclareLaunchArgument(
                "gz_args",
                default_value="-r -v 2 empty.sdf",
                description="Gazebo Sim arguments.",
            ),

            gz_sim,
            bridge,
            robot_state_publisher,
            spawn_entity,
            
            TimerAction(
                period=3.0,
                actions=[spawn_support_block],
            ),

            TimerAction(
                period=4.0,
                actions=[spawn_cooperative_bar],
            ),

            RegisterEventHandler(
                OnProcessExit(
                    target_action=spawn_entity,
                    on_exit=[joint_state_broadcaster_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=joint_state_broadcaster_spawner,
                    on_exit=[left_arm_controller_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=left_arm_controller_spawner,
                    on_exit=[right_arm_controller_spawner],
                )
            ),
            
            RegisterEventHandler(
                OnProcessExit(
                    target_action=right_arm_controller_spawner,
                    on_exit=[left_hand_controller_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=left_hand_controller_spawner,
                    on_exit=[right_hand_controller_spawner],
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=right_hand_controller_spawner,
                    on_exit=[
                        move_group_node,
                        rviz_node,
                        TimerAction(
                            period=8.0,
                            actions=[dual_arm_demo_node],
                        ),
                    ],
                )
            ),
        ]
    )