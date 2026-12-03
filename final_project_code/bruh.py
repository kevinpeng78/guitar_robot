"""bruh.py

   This is a skeleton for HW6 Problem 4.  PLEASE EDIT (SEARCH FOR FIXME)!

   This uses the inverse kinematics from Problem 3, but adds a more
   complex trajectory.

   Node:        /trajectory
   Publish:     /joint_states           sensor_msgs/JointState
                /pose                   geometry_msgs.msg/PoseStamped
                /twist                  geometry_msgs.msg/TwistStamped

"""

import rclpy
import numpy as np
import tf2_ros
from enum import Enum

from math import pi, sin, cos, acos, atan2, sqrt, fmod, exp

from asyncio import Future
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header
from typing import Final

# Grab the Utilities
from utils.TransformHelpers import *
from utils.TrajectoryUtils import *

# Grab the general fkin from HW5 P6.
from final_project_code.KinChain import KinematicChain


class Fingers(Enum):
    wrist = 0
    index = 1
    middle = 2
    ring = 3
    little = 4
    thumb = 5


#
#   Trajectory Generator Node Class
#
#   This inherits all the standard ROS node stuff, but adds an
#   update() method to be called regularly by an internal timer and a
#   shutdown method to stop the timer.
#
#   Arguments are the node name and a future object (to force a shutdown).
#
class TrajectoryNode(Node):
    # Initialization.

    def __init__(self, name, future):
        # Initialize the node and store the future object (to end).
        super().__init__(name)
        self.future = future

        ##############################################################
        # INITIALIZE YOUR TRAJECTORY DATA!

        self.all_joint_names = [
            "shoulder_yaw",
            "shoulder_pitch",
            "shoulder_roll",
            "elbow_flexion",
            "forearm_pronation",
            "wrist_deviation",
            "wrist_flexion",
            "index_mcp_spread",
            "index_mcp_flexion",
            "index_pip_flexion",
            "index_dip_flexion",
            "middle_mcp_spread",
            "middle_mcp_flexion",
            "middle_pip_flexion",
            "middle_dip_flexion",
            "ring_mcp_spread",
            "ring_mcp_flexion",
            "ring_pip_flexion",
            "ring_dip_flexion",
            "little_mcp_spread",
            "little_mcp_flexion",
            "little_pip_flexion",
            "little_dip_flexion",
            "thumb_cmc_opposition",
            "thumb_cmc_flexion",
            "thumb_mcp_spread",
            "thumb_mcp_flexion",
            "thumb_ip_flexion",
        ]

        # Set up the kinematic chain object.
        self.wrist_chain = KinematicChain(self, "world", "palm", self.all_joint_names)
        self.index_chain = KinematicChain(
            self, "world", "index_tip", self.all_joint_names
        )
        self.middle_chain = KinematicChain(
            self, "world", "middle_tip", self.all_joint_names
        )
        self.ring_chain = KinematicChain(
            self, "world", "ring_tip", self.all_joint_names
        )
        self.little_chain = KinematicChain(
            self, "world", "little_tip", self.all_joint_names
        )
        self.thumb_chain = KinematicChain(
            self, "world", "thumb_tip", self.all_joint_names
        )
        self.tertiary_chain = KinematicChain(
            self, "world", "thumb_distal", self.all_joint_names
        )

        # Define the matching initial joint/task positions.

        self.chains = [
            self.wrist_chain,
            self.index_chain,
            self.middle_chain,
            self.ring_chain,
            self.little_chain,
            self.thumb_chain,
        ]

        self.targets = {
            (2, 1): (-0.0257, 0.3695, -0.1046),
            (3, 1): (-0.0256, 0.3704, -0.1118),
            (1, 2): (0.0066, 0.3575, -0.0979),
            (2, 2): (0.0067, 0.3584, -0.1052),
            (3, 2): (0.0068, 0.3592, -0.1125),
            (4, 2): (0.0070, 0.3601, -0.1198),
            (5, 2): (0.0071, 0.3609, -0.1271),
            (1, 3): (0.0372, 0.3469, -0.0982),
            (2, 3): (0.0374, 0.3478, -0.1057),
            (5, 3): (0.0377, 0.3504, -0.1281),
            (6, 3): (0.0378, 0.3513, -0.1356),
        }

        self.chords = {
            #       index            middle           ring
            "C": {1: (2, 1), 2: (4, 2), 3: (5, 3)},
            "Am": {1: (2, 1), 2: (4, 2), 3: (3, 2)},
            "G": {1: (5, 2), 2: (6, 3), 3: (1, 3)},
            "D": {1: (3, 2), 2: (1, 2), 3: (2, 3)},
            "A": {1: (4, 2), 2: (3, 2), 3: (2, 2)},
            "E": {1: (3, 1), 2: (5, 2), 3: (4, 2)},
            "Em": {2: (5, 2), 3: (4, 2)},
        }

        self.p0_s = []
        self.q0_s = []

        q0_wrist = [
            -0.350,
            1.100,
            1.500,
            1.850,
            0.600,
            0.100,
            -0.120,
        ]
        q0_index = [
            0.000,
            0.241,
            1.111,
            0.705,
        ]
        q0_middle = [
            0.000,
            0.231,
            1.305,
            0.851,
        ]
        q0_ring = [
            0.000,
            0.211,
            1.166,
            0.760,
        ]
        q0_little = [
            0.000,
            0.433,
            0.510,
            0.162,
        ]
        q0_thumb = [
            0.697,
            0.690,
            -0.049,
            0.383,
            0.316,
        ]

        self.q_rest = np.hstack(
            (q0_wrist, q0_index, q0_middle, q0_ring, q0_little, q0_thumb)
        )

        p1_index = [0.125, -0.027, -0.048]
        active_tasks = [1]
        self.NUM_FINGERS = 6

        self.W = np.diag(
            np.hstack(
                [
                    (0, 0, 0) if joint_idx not in active_tasks else (1, 1, 1)
                    for joint_idx in range(self.NUM_FINGERS)
                ]
            )
        )

        # self.p1 = np.array([0, 0, 0] + p1_index + [0] * 12)
        self.p1 = self.chord_targets("C")

        self.q0 = np.zeros(len(self.all_joint_names))
        p0_s = []
        for i, chain in enumerate(self.chains):
            (p0, _, _, _) = chain.fkin(self.q0)
            p0_s.append(p0)

        self.p0 = np.hstack(p0_s)
        self.qc = self.q0
        self.e = np.zeros(18)
        self.e_t = np.zeros(3)
        self.lam = 20
        self.lam_s = 20
        self.lam_t = [20, 5, 5]

        self.T0 = 3
        self.T_cycle = 5

        ##############################################################
        # Setup the logistics of the node:
        # Add publishers to send the joint and task commands.  Also
        # add a TF broadcaster, so the desired pose appears in RVIZ.
        self.pubjoint = self.create_publisher(JointState, "/joint_states", 10)
        # self.pubpose = self.create_publisher(PoseStamped, "/pose", 10)
        # self.pubtwist = self.create_publisher(TwistStamped, "/twist", 10)
        self.tfbroad = tf2_ros.TransformBroadcaster(self)

        self.tip_names = ["wrist", "index", "middle", "ring", "little", "thumb"]
        self.pose_pubs = {
            name: self.create_publisher(PoseStamped, f"/tip/{name}/pose", 10)
            for name in self.tip_names
        }
        self.twist_pubs = {
            name: self.create_publisher(TwistStamped, f"/tip/{name}/twist", 10)
            for name in self.tip_names
        }

        # Wait for a connection to happen.  This isn't necessary, but
        # means we don't start until the rest of the system is ready.
        self.get_logger().info("Waiting for a /joint_states subscriber...")
        while not self.count_subscribers("/joint_states"):
            pass

        # Set up the timer to update at 100Hz, with (t=0) occuring in
        # the first update cycle (dt) from now.
        self.dt = 0.01  # 100Hz.
        self.t = -self.dt  # Seconds since start
        self.now = self.get_clock().now()  # ROS time since 1970
        self.timer = self.create_timer(self.dt, self.update)
        self.get_logger().info(
            "Running with dt of %f seconds (%fHz)" % (self.dt, 1 / self.dt)
        )

    def set_active_fingers(self, used_fingers: list):
        return np.diag(
            np.hstack(
                [
                    (0, 0, 0) if finger_idx not in used_fingers else (1, 1, 1)
                    for finger_idx in range(self.NUM_FINGERS)
                ]
            )
        )

    def chord_targets(self, name):
        used_fingers = self.chords[name].keys()
        self.W = np.diag(
            np.hstack(
                [
                    (0, 0, 0) if finger_idx not in used_fingers else (1, 1, 1)
                    for finger_idx in range(self.NUM_FINGERS)
                ]
            )
        )

        full_x = [
            (
                self.targets[self.chords[name][finger_idx]]
                if finger_idx in used_fingers
                else (0, 0, 0)
            )
            for finger_idx in range(self.NUM_FINGERS)
        ]
        return np.hstack(full_x)

    # Shutdown
    def shutdown(self):
        # Destroy the timer, then shut down the node.
        self.timer.destroy()
        self.destroy_node()

    # Update - send a new joint command every time step.
    def update(self):
        # Increment time.  We do so explicitly to avoid system jitter.
        self.t = self.t + self.dt
        self.now = self.now + rclpy.time.Duration(seconds=self.dt)

        ##############################################################
        # COMPUTE THE TRAJECTORY AT THIS TIME INSTANCE.

        # # Stop everything after 11s - makes the graphing nicer.
        # if self.t > 13.0:
        #     self.future.set_result("Trajectory has ended")
        #     return

        t_wrap = self.t % self.T0
        (s0, s0dot) = goto(t_wrap, self.T0, 0.0, 1.0)

        pd = self.p0 + (self.p1 - self.p0) * s0
        vd = (self.p1 - self.p0) * s0dot

        Rd = Reye()
        wd = np.zeros(3)

        pc_s, Rc_s, Jv_s, Jw_s, vd_s, wd_s = [], [], [], [], [], []

        for i, chain in enumerate(self.chains):
            pc, Rc, Jv, Jw = chain.fkin(self.qc)
            pc_s.append(pc)
            Rc_s.append(Rc)
            Jw_s.append(Jw)
            Jv_s.append(Jv)

        Jv = np.vstack(Jv_s)

        q_dot_s = self.lam_s * (self.q_rest - self.qc)
        pc = np.hstack(pc_s)

        x_tip, _, Jv_t, _ = self.tertiary_chain.fkin(self.qc)
        # R_TARGET = 3
        # THETA_TARGET = np.pi / 2
        # x_com = self.W @ pc

        x_hat = np.array((1, 0, 0)).reshape(3, 1)
        y_hat = np.array((0, 1, 0)).reshape(3, 1)
        z_hat = np.array((0, 0, 1)).reshape(3, 1)
        x_tip = x_tip.reshape(3, 1)
        radial_term = (
            self.lam_t[0] * 2 * x_tip.T @ (x_hat @ x_hat.T + y_hat @ y_hat.T) @ Jv_t
        )
        theta_term = (
            self.lam_t[1]
            / (1 + ((x_tip.T @ x_hat) / (x_tip.T @ y_hat)) ** 2)
            * (
                (x_tip.T @ y_hat @ x_hat.T - x_tip.T @ x_hat @ y_hat.T)
                / (x_tip.T @ y_hat) ** 2
            )
            @ Jv_t
        )
        axial_term = self.lam_t[2] * z_hat.T @ Jv_t
        q_dot_t = (radial_term + theta_term + axial_term).ravel()

        qcdot = np.linalg.pinv(self.W @ Jv) @ (self.W @ vd + self.lam * self.e) + (
            np.eye(28) - np.linalg.pinv(self.W @ Jv) @ self.W @ Jv
        ) @ (q_dot_s + q_dot_t)

        self.qc += self.dt * qcdot
        self.e = ep(pd, pc)

        # qcdot = np.linalg.pinv(Jv) @ (vd + self.lam * self.e)
        # self.e = ep(pd, pc)
        # Jw = np.hstack(Jw_s)
        # Rc = np.hstack(Rc_s)

        ##############################################################
        # Finish by publishing the data (joint and task commands).
        #  qc and qcdot = Joint Commands  as  /joint_states  to view/plot
        #  pd and Rd    = Task pos/orient as  /pose & TF     to view/plot
        #  vd and wd    = Task velocities as  /twist         to      plot
        header = Header(stamp=self.now.to_msg(), frame_id="world")
        self.pubjoint.publish(
            JointState(
                header=header,
                name=self.all_joint_names,
                position=self.qc.tolist(),
                velocity=qcdot.tolist(),
            )
        )
        for name, Rd, pd, vd, wd in zip(self.tip_names, Rc_s, pc_s, vd_s, wd_s):
            self.pose_pubs[name].publish(
                PoseStamped(header=header, pose=Pose_from_Rp(Rd, pd))
            )
            self.twist_pubs[name].publish(
                TwistStamped(header=header, twist=Twist_from_vw(vd, wd))
            )
            # self.tfbroad.sendTransform(
            #     TransformStamped(
            #         header=header,
            #         child_frame_id="desired",
            #         transform=Transform_from_Rp(Rd, pd),
            #     )
            # )
            #


#
#  Main Code
#
def main(args=None):
    # Initialize ROS.
    rclpy.init(args=args)

    # Create a future object to signal when the trajectory ends.
    future = Future()

    # Initialize the trajectory generator node.
    trajectory = TrajectoryNode("trajectory", future)

    # Spin, meaning keep running (taking care of the timer callbacks
    # and message passing), until interrupted or the trajectory is
    # complete (as signaled by the future object).
    rclpy.spin_until_future_complete(trajectory, future)

    # Report the reason for shutting down.
    if future.done():
        trajectory.get_logger().info("Stopping: " + future.result())
    else:
        trajectory.get_logger().info("Stopping: Interrupted")

    # Shutdown the node and ROS.
    trajectory.shutdown()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
