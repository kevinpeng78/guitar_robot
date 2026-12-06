"""
Launch Final Project: view the world-mounted guitar and arm in RViz

ros2 launch final_project_code final_project_test.launch.py

Modified from Hw6
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory as pkgdir

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.actions import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    ######################################################################
    # LOCATE FILES

    # Locate the RVIZ configuration file.
    rvizcfg = os.path.join(pkgdir("utils"), "rviz", "viewurdf.rviz")

    # Locate the URDF file.
    urdf = os.path.join(
        pkgdir("final_project_code"), "urdf", "left_hand_wrist_forearm.urdf"
    )

    # Load the robot's URDF file (XML).
    with open(urdf, "r") as file:
        robot_description = file.read()

    ######################################################################
    # PREPARE THE LAUNCH ELEMENTS

    # Configure a node for the robot_state_publisher.
    node_robot_state_publisher = Node(
        name="robot_state_publisher",
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[{"robot_description": robot_description}],
    )

    # Configure a node for RVIZ
    node_rviz = Node(
        name="rviz",
        package="rviz2",
        executable="rviz2",
        output="screen",
        arguments=["-d", rvizcfg],
        on_exit=Shutdown(),
    )

    # Configure a node for the joint trajectory
    node_trajectory = Node(
        name="trajectory",
        package="final_project_code",
        executable="bruh",
        output="screen",
    )

    ######################################################################
    # RETURN THE ELEMENTS IN ONE LIST
    return LaunchDescription(
        [
            # Start the robot_state_publisher, RVIZ, and the trajectory.
            node_robot_state_publisher,
            node_rviz,
            node_trajectory,
        ]
    )


#
# def start_scene(context):
#     share = Path(get_package_share_directory("final_project_code"))
#     pose = {
#         key: LaunchConfiguration(key).perform(context)
#         for key in ("board_xyz", "board_rpy")
#     }
#     model = xacro.process_file(
#         str(share / "urdf/guitar_robot.urdf.xacro"), mappings=pose
#     ).toxml()
#     gui = LaunchConfiguration("gui")
#     # Start the sliders at the fretting posture defined by q_rest in bruh.py.
#     preview_joints = {
#         "zeros.shoulder_yaw": -0.35,
#         "zeros.shoulder_pitch": 1.9,
#         "zeros.shoulder_roll": 1.35,
#         "zeros.elbow_flexion": 1.85,
#         "zeros.forearm_pronation": -0.35,
#         "zeros.wrist_deviation": 0.1,
#         "zeros.wrist_flexion": -0.12,
#         "zeros.index_mcp_spread": 0.0,
#         "zeros.index_mcp_flexion": 0.241,
#         "zeros.index_pip_flexion": 1.111,
#         "zeros.index_dip_flexion": 0.705,
#         "zeros.middle_mcp_spread": 0.0,
#         "zeros.middle_mcp_flexion": 0.231,
#         "zeros.middle_pip_flexion": 1.305,
#         "zeros.middle_dip_flexion": 0.851,
#         "zeros.ring_mcp_spread": 0.0,
#         "zeros.ring_mcp_flexion": 0.211,
#         "zeros.ring_pip_flexion": 1.166,
#         "zeros.ring_dip_flexion": 0.76,
#         "zeros.little_mcp_spread": 0.0,
#         "zeros.little_mcp_flexion": 0.433,
#         "zeros.little_pip_flexion": 0.51,
#         "zeros.little_dip_flexion": 0.162,
#         "zeros.thumb_cmc_opposition": 0.697,
#         "zeros.thumb_cmc_flexion": 0.69,
#         "zeros.thumb_mcp_spread": -0.049,
#         "zeros.thumb_mcp_flexion": 0.383,
#         "zeros.thumb_ip_flexion": 0.316,
#     }
#     return [
#         Node(
#             package="robot_state_publisher",
#             executable="robot_state_publisher",
#             parameters=[{"robot_description": ParameterValue(model, value_type=str)}],
#         ),
#         Node(
#             package="joint_state_publisher_gui",
#             executable="joint_state_publisher_gui",
#             parameters=[preview_joints],
#             condition=IfCondition(gui),
#         ),
#         Node(
#             package="final_project_code",
#             executable="bruh",
#             name="trajectory",
#             condition=UnlessCondition(gui),
#             output="screen",
#         ),
#         Node(
#             package="rviz2",
#             executable="rviz2",
#             arguments=["-d", str(share / "rviz/guitar.rviz")],
#             on_exit=Shutdown(),
#         ),
#     ]
#
#
# def generate_launch_description():
#     return LaunchDescription(
#         [
#             DeclareLaunchArgument(
#                 "board_xyz",
#                 default_value="-0.055843 0.379080 -0.114797",
#                 description="Nut position in world coordinates (meters)",
#             ),
#             DeclareLaunchArgument(
#                 "board_rpy",
#                 default_value="-1.455352 0.023966 -0.330674",
#                 description="Board roll, pitch, yaw (radians)",
#             ),
#             DeclareLaunchArgument(
#                 "gui",
#                 default_value="true",
#                 description="Use joint sliders, or false for the project trajectory",
#             ),
#             OpaqueFunction(function=start_scene),
#         ]
#     )
