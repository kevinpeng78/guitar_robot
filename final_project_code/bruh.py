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
import matplotlib.pyplot as plt

# Grab the Utilities
from utils.TransformHelpers import *
from utils.TrajectoryUtils import *

# Grab the general fkin from HW5 P6.
from final_project_code.KinChain import KinematicChain


class Fingers(Enum):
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
        # self.tertiary_chain = KinematicChain(
        #     self, "world", "thumb_distal", self.all_joint_names
        # )
        self.tertiary_chain = KinematicChain(
            self, "world", "middle_mcp_spread_link", self.all_joint_names
        )

        knuckle_joints = ["index", "middle", "ring", "little"]
        self.knuckles = [
            KinematicChain(self, "world", f"{finger_name}_middle", self.all_joint_names)
            for finger_name in knuckle_joints
        ]
        self.mcp_chains = [
            KinematicChain(
                self, "world", f"{finger_name}_proximal", self.all_joint_names
            )
            for finger_name in knuckle_joints
        ]

        # Define the matching initial joint/task positions.

        self.chains = [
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
        q0_thumb = [0.594, 0.690, -0.049, 0.383, 0.316]

        self.q_rest = np.hstack(
            (q0_wrist, q0_index, q0_middle, q0_ring, q0_little, q0_thumb)
        )

        self.q_rest = np.array(
            [
                -0.350,
                1.100,
                1.500,
                1.850,
                0.600,
                0.000,
                0.000,
                0.000,
                0.241,
                1.111,
                0.705,
                0.000,
                0.231,
                1.305,
                0.851,
                0.000,
                0.211,
                1.166,
                0.760,
                0.000,
                0.433,
                0.510,
                0.162,
                0.950,
                0.690,
                -0.049,
                0.383,
                0.316,
            ]
        )

        self.NUM_FINGERS = 5

        # Chord Targets -- chord name: time to move to chord, time to release chord

        self.song = {"C": (0, 3), "C": (3, 7)}

        self.chord_targets = {
            i: (*self.define_chord_positions(name), time_pair[0], time_pair[1])
            for i, (name, time_pair) in enumerate(self.song.items())
        }
        self.curr_chord_idx = 0

        # self.q0 = np.zeros(len(self.all_joint_names))
        self.q0 = np.array(
            [
                -0.350,
                1.100,
                1.500,
                1.850,
                0.600,
                0.100,
                -0.120,
                0.000,
                0.241,
                1.111,
                0.705,
                0.000,
                0.231,
                1.305,
                0.851,
                0.000,
                0.211,
                1.166,
                0.760,
                0.000,
                0.433,
                0.510,
                0.162,
                0.697,
                0.690,
                -0.049,
                0.383,
                0.316,
            ]
        )
        p0_s, R0_s = [], []
        for i, chain in enumerate(self.chains):
            (p0, R0, _, _) = chain.fkin(self.q0)
            p0_s.append(p0)
            R0_s.append(R0)

        self.p0 = np.hstack(p0_s)
        self.R0 = np.hstack(R0_s)
        self.qc = self.q0
        self.ep = np.zeros(self.NUM_FINGERS * 3)
        self.eR = np.zeros(self.NUM_FINGERS * 2)
        self.e_t = np.zeros(3)
        self.e_thumb = np.zeros(4)
        self.lam = 20
        self.lam_s = 10
        self.lam_t = [10, 3, 3]
        self.lam_q = 0.01
        self.last_t = 0

        self.last_chord_R_s = None
        self.T_initialization = 3

        # definitions for computing orientation targets
        self.N_FRETBOARD = -np.array(
            [0.325620, 0.941424, 0.087711]
        )  # normal to fretboard
        self.N_NUT_TO_BRIDGE = np.array(
            [0.945478, -0.324858, -0.023229]
        )  # from nut to bridge
        third_n = np.cross(self.N_FRETBOARD, self.N_NUT_TO_BRIDGE)
        third_n /= np.linalg.norm(third_n)

        self.NOMINAL_R = np.column_stack(
            (self.N_FRETBOARD, self.N_NUT_TO_BRIDGE, third_n)
        )
        self.N_SELECT = np.array(((0, 1, 0), (0, 0, 1)))
        self.q_dot_t_prev = None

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

        self.pd_data = []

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
        self.TIME_TO_REACH_CHORD = 1

    def define_chord_positions(self, name):
        used_fingers = self.chords[name].keys()
        W_square = np.diag(
            np.hstack(
                [
                    [0] * 3 if finger_idx not in used_fingers else [1] * 3
                    for finger_idx in range(self.NUM_FINGERS)
                ]
            )
        )
        # remove the "x axis"
        keep_mask = [False if i % 3 == 0 else True for i in range(self.NUM_FINGERS * 3)]
        W_2_dof = W_square[:, keep_mask]
        full_x = [
            (
                self.targets[self.chords[name][finger_idx]]
                if finger_idx in used_fingers
                else (0, 0, 0)
            )
            for finger_idx in range(self.NUM_FINGERS)
        ]
        return W_square, W_2_dof, np.hstack(full_x)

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

        # Stop everything after 11s - makes the graphing nicer.
        if self.t > self.T_initialization:
            fig, axs = plt.subplots(3)
            self.pd_data = np.array(self.pd_data)
            time = np.linspace(0, self.t, self.pd_data.shape[0])
            FINGER_NAMES = {
                1: "index",
                2: "middle",
                3: "ring",
                4: "little",
                5: "thumb",
            }
            for finger_idx in range(1, 5):
                axs[0].plot(
                    time,
                    self.pd_data[:, finger_idx * 3],
                    label=FINGER_NAMES[finger_idx],
                )
                axs[1].plot(
                    time,
                    self.pd_data[:, finger_idx * 3 + 1],
                    label=FINGER_NAMES[finger_idx],
                )
                axs[2].plot(
                    time,
                    self.pd_data[:, finger_idx * 3 + 2],
                    label=FINGER_NAMES[finger_idx],
                )
            axs[0].set_ylabel("x")
            axs[1].set_ylabel("y")
            axs[2].set_ylabel("z")
            plt.legend()
            plt.savefig("my_plot.png", dpi=300, bbox_inches="tight")
            plt.show()

            self.future.set_result("Trajectory has ended")
            return

        vd = np.zeros(self.NUM_FINGERS * 3)

        # flag to record the chord position
        record_chord_pos = False

        wd_s, Rd_s = [], []
        W_p, W_s = None, None
        if self.t < self.T_initialization:
            (s, sdot) = goto(self.t, self.T_initialization, 0.0, 1.0)
            # the first chord position is actually the last one in the loop
            W_p, W_s, first_chord_pos, _, _ = self.chord_targets[
                len(self.chord_targets) - 1
            ]
            pd = self.p0 + (first_chord_pos - self.p0) * s
            vd = (first_chord_pos - self.p0) * sdot

            for i in range(self.NUM_FINGERS):
                n, alpha = axisangle_from_R(self.NOMINAL_R)
                Rd_s.append(Rotn(n, alpha * s))
                wd_s.append(n * alpha * sdot)
            record_chord_pos = True

        else:
            # get the last chord end time
            FINAL_END_TIME = self.chord_targets[len(self.chord_targets) - 1][-1]
            FIRST_END_TIME = self.chord_targets[0][-1]
            t_wrap = (self.t - self.T_initialization) % FINAL_END_TIME

            if (
                t_wrap < FIRST_END_TIME
                and self.curr_chord_idx == len(self.chord_targets) - 1
            ):
                # go to next chord
                self.curr_chord_idx = (self.curr_chord_idx + 1) % len(
                    self.chord_targets
                )

            W_p, W_s, curr_chord_pos, chord_start, chord_end = self.chord_targets[
                self.curr_chord_idx
            ]

            (s, sdot) = goto(t_wrap - chord_start, self.TIME_TO_REACH_CHORD, 0.0, 1.0)

            _, _, prev_chord_pos, _, _ = self.chord_targets[
                (self.curr_chord_idx - 1) % len(self.chord_targets)
            ]

            if t_wrap >= chord_end:
                # go to next chord
                self.curr_chord_idx = (self.curr_chord_idx + 1) % len(
                    self.chord_targets
                )
            # if on the last chord and it wraps around go to next chord

            # avoid issues with wrapping
            if t_wrap > chord_start + self.TIME_TO_REACH_CHORD:
                # hold chord position
                pd = curr_chord_pos
                vd = np.zeros(self.NUM_FINGERS * 3)
                wd = np.zeros(self.NUM_FINGERS * 3)
                record_chord_pos = True
            else:
                pd = prev_chord_pos + (curr_chord_pos - prev_chord_pos) * s
                vd = (curr_chord_pos - prev_chord_pos) * sdot

            for i in range(self.NUM_FINGERS - 1):
                R_target = self.last_chord_R_s[i].T @ self.NOMINAL_R
                n, alpha = axisangle_from_R(R_target)
                Rd_s.append(Rotn(n, alpha * s))
                wd_s.append(n * alpha * sdot)

        wd = np.hstack(wd_s)

        pc_s, Rc_s, Jv_s, Jw_s, vd_s = [], [], [], [], []

        modified_w = []

        for i, chain in enumerate(self.chains):
            pc, Rc, Jv, Jw = chain.fkin(self.qc)
            pc_s.append(pc)
            Rc_s.append(Rc)
            Jw_s.append(self.N_SELECT @ Rc.T @ Jw)
            modified_w.append(self.N_SELECT @ Rc.T @ wd_s[i])
            Jv_s.append(Jv)

        Jv = np.vstack(Jv_s)
        Jw = np.vstack(Jw_s)
        wd = np.hstack(modified_w)
        pc = np.hstack(pc_s)
        Jp = W_p @ Jv
        q_dot_p = np.linalg.pinv(Jp) @ W_p @ (vd + self.lam * self.ep)
        print(W_p.shape)

        # compute thumb task
        x_tip, R_thumb_tip, Jv_thumb, Jw_thumb = self.thumb_chain.fkin(self.qc)
        x_nut = np.array([-0.057821, 0.379461, -0.114779]).reshape(3, 1)
        n_nut_to_bridge = self.N_NUT_TO_BRIDGE.reshape(3, 1)
        x_tip = x_tip.reshape(3, 1)
        R = 0.025
        P = np.eye(3) - n_nut_to_bridge @ n_nut_to_bridge.T
        w = P @ (x_tip - x_nut)

        w_hat = -(w / np.linalg.norm(w)).ravel()
        third_n = np.cross(w_hat, self.N_NUT_TO_BRIDGE)
        third_n /= np.linalg.norm(third_n)
        R_target_thumb = np.column_stack((w_hat, self.N_NUT_TO_BRIDGE, third_n))

        n, alpha = axisangle_from_R(R_target_thumb)
        Rd_s[-1] = Rotn(n, alpha * s)
        wd_thumb = n * alpha * sdot

        if record_chord_pos:
            self.last_chord_R_s = Rc_s

        null_primary = np.eye(28) - np.linalg.pinv(Jp) @ Jp

        modified_Jw_thumb = self.N_SELECT @ R_thumb_tip.T @ Jw_thumb
        modified_wd_thumb = self.N_SELECT @ R_thumb_tip.T @ wd_thumb

        # n_back = np.array([-0.325620, -0.941424, -0.087711])
        # n_back = P @ n_back
        # n_back = n_back / np.linalg.norm(n_back)

        r = (w.T @ w).item()
        Jr = 2 * w.T @ Jv_thumb
        vr = R**2 - r

        n_back = self.N_FRETBOARD.reshape(1, 3)
        J_back = n_back @ P @ Jv_thumb
        v_back = -(R - (n_back @ w.ravel()))
        Js = np.vstack((Jr, J_back, modified_Jw_thumb))
        vs = np.hstack((vr, v_back, modified_wd_thumb))

        q_dot_s = np.linalg.pinv(Js @ null_primary) @ (
            vs + 10 * self.e_thumb - Js @ q_dot_p
        )

        primary_secondary_space = np.vstack((Jp, Js))
        null_primary_secondary = (
            np.eye(28)
            - np.linalg.pinv(primary_secondary_space) @ primary_secondary_space
        )
        q_dot_ps = q_dot_p + null_primary @ q_dot_s

        x_proximal_s, Jv_proximal_s = [], []

        for chain in self.mcp_chains:
            x, _, Jv_proximal, _ = chain.fkin(self.qc)
            x_proximal_s.append(x.ravel())
            Jv_proximal_s.append(Jv_proximal)

        grad_spread = np.zeros(null_primary_secondary.shape[0])

        for i in range(len(x_proximal_s)):
            for j in range(i + 1, len(x_proximal_s)):
                delta_x = x_proximal_s[i] - x_proximal_s[j]
                delta_J = Jv_proximal_s[i] - Jv_proximal_s[j]
                separation = self.N_NUT_TO_BRIDGE @ delta_x
                grad_spread += delta_J.T @ self.N_NUT_TO_BRIDGE * separation

        k_spread = 10.0
        weight_spread = 0
        beta = 0.4
        gamma = 0.01

        q_dot_spread = k_spread * grad_spread
        q_dot_rest = self.lam_s * (self.q_rest - self.qc)
        v_orientation = wd + self.lam * self.eR

        N = null_primary_secondary

        A = np.vstack(
            (
                W_s @ Jw @ N,
                np.sqrt(weight_spread) * N,
                np.sqrt(beta) * N,
            )
        )

        b = np.hstack(
            (
                W_s @ (v_orientation - Jw @ q_dot_ps),
                np.sqrt(weight_spread) * (q_dot_spread - q_dot_ps),
                np.sqrt(beta) * (q_dot_rest - q_dot_ps),
            )
        )

        q_dot_t = np.linalg.solve(
            A.T @ A + gamma**2 * np.eye(A.shape[1]),
            A.T @ b,
        )

        # tertiary task maximizes distance of MCP from fretboard
        # x_mcp, _, Jv_mcp, _ = self.tertiary_chain.fkin(self.qc)
        # x_mcp = x_mcp.reshape(3, 1)
        # w_mcp = P @ (x_mcp - x_nut)
        # r_mcp = (w_mcp.T @ w_mcp).item()
        # Jr_mcp = 2 * w_mcp.T @ Jv_mcp
        # R_mcp = 0.04
        # vr_mcp = (R_mcp**2 - r_mcp)
        # q_dot_t = np.linalg.pinv(Jr_mcp @ null_primary_secondary) @ (
        #     vr_mcp - Jr_mcp @ q_dot_ps
        # )
        #
        # pst_space = np.vstack((Jp, Js, Jr_mcp))
        # null_pst = (
        #     np.eye(28)
        #     - np.linalg.pinv(pst_space) @ pst_space
        # )
        # q_dot_pst = q_dot_p + null_primary @ q_dot_s + null_primary_secondary @ q_dot_t
        #
        #
        # v_orientation = wd + self.lam * self.eR
        # beta = 0.1
        # A = np.vstack((
        #     W_s @ Jw @ null_pst,
        #     np.sqrt(beta) * null_pst,
        # ))
        # q_dot_rest = self.lam_s * (self.q_rest - self.qc)
        # b = np.hstack((
        #     W_s @ (v_orientation - Jw @ q_dot_pst),
        #     np.sqrt(beta) * (q_dot_rest  - q_dot_pst)
        # ))
        # print(A.shape)
        # J_Dinv = lambda gamma: np.linalg.inv(A.T @ A + gamma**2 * np.eye(A.shape[1])) @ A.T
        # q_dot_q = J_Dinv(0.01) @ b

        # if self.q_dot_t_prev is None:
        #     q_dot_t = null_primary_secondary @ np.linalg.pinv(A) @ b
        # else:
        #     fuu = 0.1
        #     q_dot_t = fuu * null_primary_secondary @ np.linalg.pinv(A) @ b + (1 - fuu) * self.q_dot_t_prev
        # self.q_dot_t_prev = q_dot_t

        # q_dot_t = np.linalg.pinv(W_s @ Jw @ null_primary_secondary) @ W_s @ (wd + self.lam * self.eR - Jw @ (q_dot_p +  null_primary @ q_dot_s))

        ep_thumb = (R**2 - np.linalg.norm(w)) * 0
        eR_thumb = self.N_SELECT @ R_thumb_tip.T @ (np.cross(R_thumb_tip[:, 0], w_hat))
        self.e_thumb = np.hstack((ep_thumb, 0, eR_thumb))

        qcdot = (
            q_dot_p
            + null_primary @ q_dot_s
            # + null_primary_secondary @ q_dot_t
        )
        self.qc += self.dt * qcdot
        total_err_R = []
        for i in range(self.NUM_FINGERS):
            err_R = np.cross(
                Rc_s[i][:, 0], self.N_FRETBOARD
            )  # get x axis vector and check its alignment with n
            total_err_R.append(self.N_SELECT @ Rc_s[i].T @ err_R)
        # self.e = np.concatenate((err_p, np.hstack(total_err_R)))
        self.eR = np.hstack(total_err_R)
        self.ep = ep(pd, pc)
        self.pd_data.append(pd)
        self.last_t = self.t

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
        for name, Rd, pd, vd, wd in zip(self.tip_names, Rd_s, pc_s, vd_s, wd_s):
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

