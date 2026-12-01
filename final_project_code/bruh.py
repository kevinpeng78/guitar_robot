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

from math import pi, sin, cos, acos, atan2, sqrt, fmod, exp

from asyncio import Future
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Header

# Grab the Utilities
from utils.TransformHelpers import *
from utils.TrajectoryUtils import *

# Grab the general fkin from HW5 P6.
from final_project_code.KinChain import KinematicChain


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

        # build a kinematic chain for each finger

        # self.wrist_joint_names = [
        #     "shoulder_yaw",
        #     "shoulder_pitch",
        #     "shoulder_roll",
        #     "elbow_flexion",
        #     "forearm_pronation",
        #     "wrist_deviation",
        #     "wrist_flexion",
        # ]
        #
        # self.index_joint_names = [
        #     "index_mcp_spread",
        #     "index_mcp_flexion",
        #     "index_pip_flexion",
        #     "index_dip_flexion",
        # ]
        # self.middle_joint_names = [
        #     "middle_mcp_spread",
        #     "middle_mcp_flexion",
        #     "middle_pip_flexion",
        #     "middle_dip_flexion",
        # ]
        # self.ring_joint_names = [
        #     "ring_mcp_spread",
        #     "ring_mcp_flexion",
        #     "ring_pip_flexion",
        #     "ring_dip_flexion",
        # ]
        # self.little_joint_names = [
        #     "little_mcp_spread",
        #     "little_mcp_flexion",
        #     "little_pip_flexion",
        #     "little_dip_flexion",
        # ]
        # self.thumb_joint_names = [
        #     "thumb_cmc_opposition",
        #     "thumb_cmc_flexion",
        #     "thumb_mcp_spread",
        #     "thumb_mcp_flexion",
        #     "thumb_ip_flexion",
        # ]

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
        self.ring_chain = KinematicChain(self, "palm", "ring_tip", self.all_joint_names)
        self.little_chain = KinematicChain(
            self, "world", "little_tip", self.all_joint_names
        )
        self.thumb_chain = KinematicChain(
            self, "world", "thumb_tip", self.all_joint_names
        )
        self.tertiary_chain = KinematicChain(
            self, "world", "thumb_ip_flexion", self.all_joint_names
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
        # self.joints = [
        #     self.wrist_joint_names,
        #     self.index_joint_names,
        #     self.middle_joint_names,
        #     self.ring_joint_names,
        #     self.little_joint_names,
        #     self.thumb_joint_names,
        # ]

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

        self.W = np.diag(
            np.hstack(
                [
                    (0, 0, 0) if joint_idx not in active_tasks else (1, 1, 1)
                    for joint_idx in range(6)
                ]
            )
        )

        self.p1 = np.array([0, 0, 0] + p1_index + [0] * 12)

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
        self.lam_t = 20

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

        # qcdot = np.linalg.pinv(self.W @ Jv) @ (self.W @ vd + self.lam * self.e)

        q_dot_s = self.lam_s * (self.q_rest - self.qc)

        Jvt = self.tertiary_chain.fkin(self.qc)
        q_dot_t = self.lam_t * Jvt @ self.e_t

        qcdot = np.linalg.pinv(self.W @ Jv) @ (self.W @ vd + self.lam * self.e) + (
            np.eye(28) - np.linalg.pinv(self.W @ Jv) @ self.W @ Jv
        ) @ (q_dot_s + q_dot_t)

        self.qc += self.dt * qcdot
        pc = np.hstack(pc_s)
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
