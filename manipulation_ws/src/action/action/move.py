#!/usr/bin/env python3
"""
ik_service.py — Receive 6D pose -> Compute IK -> Publish trajectory
"""

import math
import time
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup, MutuallyExclusiveCallbackGroup
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped
from builtin_interfaces.msg import Duration
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetPositionIK
from action_interfaces.srv import Move


WAIT_EXTRA_SEC = 5.0  # wait at most trajectory duration + this before giving up
Q7_LIMIT = 3.0159 - 0.1  # fr3_joint7 limit with safety margin (rad)


def normalize_quat(qx, qy, qz, qw):
    n = math.sqrt(qx*qx + qy*qy + qz*qz + qw*qw)
    return (qx/n, qy/n, qz/n, qw/n) if n else (1.0, 0.0, 0.0, 0.0)


class MoveService(Node):
    def __init__(self):
        super().__init__('move_service')

        self.srv_group = ReentrantCallbackGroup()

        self.create_service(
            Move, 'move_service',
            self.move_cb, callback_group=self.srv_group
        )

        # IK client
        self.ik_client = self.create_client(
            GetPositionIK, '/compute_ik',
            callback_group=self.srv_group
        )
        while not self.ik_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Wait for /compute_ik ...')

        self.current_js = JointState()
        self.create_subscription(
            JointState, '/joint_states',
            self.joint_state_cb,
            10
        )

        # Trajectory publisher
        self.traj_pub = self.create_publisher(
            JointTrajectory,
            '/fr3_arm_controller/joint_trajectory',
            10
        )
    
    def joint_state_cb(self, msg: JointState):
        self.current_js = msg
        # print(f'Receive joint angle：{msg.name} = {msg.position}')


    # ------------------- Main callback -------------------
    def move_cb(self, req: Move.Request, res: Move.Response):
        if not self.current_js.name:             # Joint angles not received yet
            self.get_logger().warn('joint_states not ready, ignoring request')
            res.success = False
            return res

        qx, qy, qz, qw = normalize_quat(req.qx, req.qy, req.qz, req.qw)
        print(f'Receive request：x={req.x}, y={req.y}, z={req.z}, q=({qx}, {qy}, {qz}, {qw})')
        # Assemble IK request
        ik_req = GetPositionIK.Request()
        ik = ik_req.ik_request
        ik.group_name, ik.avoid_collisions = 'fr3_arm', True
        ik.pose_stamped = PoseStamped()
        ik.pose_stamped.header.frame_id = 'fr3_link0'
        ik.pose_stamped.pose.position.x = req.x
        ik.pose_stamped.pose.position.y = req.y
        ik.pose_stamped.pose.position.z = req.z
        ik.pose_stamped.pose.orientation.x = qx
        ik.pose_stamped.pose.orientation.y = qy
        ik.pose_stamped.pose.orientation.z = qz
        ik.pose_stamped.pose.orientation.w = qw
        robot_state = RobotState()
        robot_state.joint_state = self.current_js
        ik.robot_state = robot_state
        
        ik_res = self.ik_client.call(ik_req)

        ok = ik_res and ik_res.error_code.val == 1
        if ok:
            js = ik_res.solution.joint_state
            js.position = list(js.position)
            j7 = js.name.index('fr3_joint7')
            # compensate the -45° mounting of franka hand on fr3_link8
            q7 = js.position[j7] + 0.785398
            # parallel gripper is symmetric about tool z: q7 ± π gives the same grasp
            if req.allow_flip and abs(q7) > Q7_LIMIT:
                q7 -= math.copysign(math.pi, q7)
                self.get_logger().info(f'🔄 joint7 flipped by 180°: {js.position[j7] + 0.785398:.3f} -> {q7:.3f}')
            if abs(q7) > Q7_LIMIT:
                self.get_logger().error(f'❌ joint7={q7:.3f} exceeds limit ±{Q7_LIMIT:.3f}')
                res.success = False
                return res
            js.position[j7] = q7
            print(js.position, "=================")
            print(js.name, js.position)
            duration = req.duration if req.duration > 0.0 else 3.0
            self.publish_traj(js.name, js.position, duration)
            self.get_logger().info('✅ IK success, trajectory published.')

            # ===== Wait until the arm joints reach the target =====
            # Allowed position tolerance (radians), same as move_cartesian. The arm controller is PD
            # only (i = 0), so a joint can rest slightly off target; 0.01 could make this wait forever.
            pos_tol = 0.05
            arm = [f'fr3_joint{i}' for i in range(1, 8)]
            target = {n: p for n, p in zip(js.name, js.position) if n in arm}
            reached, worst, worst_err = self.wait_until_reached(target, pos_tol, duration + WAIT_EXTRA_SEC)
            if reached:
                self.get_logger().info('🎉 Robot arm reached target joint angles')
            else:
                self.get_logger().error(
                    f'❌ Not reached within {duration + WAIT_EXTRA_SEC:.1f} s: '
                    f'{worst} off by {worst_err:.3f} rad (tol {pos_tol})')

            ok = reached
        else:
            code = ik_res.error_code.val if ik_res else 'None'
            self.get_logger().error(f'❌ IK failed, code={code}')
            ok = False
        
        res.success = ok
        return res
    # ---------------------------------------------

    def wait_until_reached(self, target, tol, timeout):
        """Poll /joint_states until every joint in target ({name: rad}) is within tol.
        Returns (reached, worst_joint, worst_error). Sleeps between checks so the loop
        does not spin a CPU core or hold the GIL against the joint_states callback."""
        deadline = time.monotonic() + timeout
        next_log = time.monotonic() + 1.0
        worst, worst_err = None, float('inf')
        while time.monotonic() < deadline:
            js = self.current_js  # replaced as a whole by the callback, so read it once
            cur = dict(zip(js.name, js.position))
            if all(n in cur for n in target):
                errs = {n: abs(cur[n] - t) for n, t in target.items()}
                worst = max(errs, key=errs.get)
                worst_err = errs[worst]
                if worst_err < tol:
                    return True, worst, worst_err
                if time.monotonic() >= next_log:  # progress once per second
                    self.get_logger().info(f'… waiting: {worst} off by {worst_err:.3f} rad')
                    next_log += 1.0
            time.sleep(0.01)
        return False, worst, worst_err

    def publish_traj(self, joint_names, positions, seconds):
        arm = [f'fr3_joint{i}' for i in range(1, 8)]
        d = dict(zip(joint_names, positions))
        names = [j for j in arm if j in d]
        if not names:
            self.get_logger().error('IK solution does not contain arm joints!')
            return
        pos = [d[j] for j in names]

        traj           = JointTrajectory()
        traj.joint_names = names
        pt             = JointTrajectoryPoint()
        pt.positions   = pos
        pt.time_from_start = Duration(sec=int(seconds))
        traj.points.append(pt)
        traj.header.stamp = self.get_clock().now().to_msg()
        self.traj_pub.publish(traj)


def main():
    
    rclpy.init()
    node = MoveService()
    exec_ = MultiThreadedExecutor()
    exec_.add_node(node)
    try:
        exec_.spin()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
