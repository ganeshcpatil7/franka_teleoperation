import rclpy
import time
import numpy as np

from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from geometry_msgs.msg import Pose

from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    PositionConstraint,
    OrientationConstraint,
    BoundingVolume,
)

from shape_msgs.msg import SolidPrimitive

from rclpy.action import ActionClient


class DualArmMovePlanner(Node):

    def __init__(self):
        super().__init__("dual_arm_move_planner")

        self.get_logger().info("Dual Arm Move Planner Started")

        # ==============================
        # SUBSCRIBE TO EE TARGETS
        # [lx, ly, lz, rx, ry, rz]
        # ==============================

        self.sub = self.create_subscription(
            Float64MultiArray,
            "/dual_ee_target",
            self.target_callback,
            10
        )

        # ==============================
        # PUBLISH TRAJECTORY TO MUJOCO
        # ==============================

        self.pub = self.create_publisher(
            Float64MultiArray,
            "/joint_target",
            10
        )

        # ==============================
        # MOVEGROUP ACTION CLIENT
        # ==============================

        self.move_group_client = ActionClient(
            self,
            MoveGroup,
            "/move_action"
        )

        self.get_logger().info("Waiting for MoveGroup action server...")

        self.move_group_client.wait_for_server()

        self.get_logger().info("MoveGroup connected")

        # Current target
        self.current_target = None

        # Planning flag
        self.busy = False

        # Timer for smooth continuous updates
        self.timer = self.create_timer(0.2, self.plan_step)

    # =====================================================
    # RECEIVE TARGETS
    # =====================================================

    def target_callback(self, msg):

        if len(msg.data) != 6:
            self.get_logger().warn("Expected 6 values")
            return

        self.current_target = msg.data

    # =====================================================
    # MAIN PLANNING LOOP
    # =====================================================

    def plan_step(self):

        if self.current_target is None:
            return

        if self.busy:
            return

        self.busy = True

        lx, ly, lz, rx, ry, rz = self.current_target

        # =================================================
        # BUILD MOVEGROUP GOAL
        # =================================================

        goal_msg = MoveGroup.Goal()

        request = goal_msg.request

        request.group_name = "both_arms"

        request.num_planning_attempts = 5
        request.allowed_planning_time = 2.0
        request.max_velocity_scaling_factor = 0.1
        request.max_acceleration_scaling_factor = 0.1

        # =================================================
        # LEFT ARM CONSTRAINT
        # =================================================

        left_constraint = Constraints()

        left_pos = PositionConstraint()

        left_pos.header.frame_id = "world"
        left_pos.link_name = "left_panda_hand"

        sphere = SolidPrimitive()
        sphere.type = SolidPrimitive.SPHERE
        sphere.dimensions = [0.01]

        left_pose = Pose()
        left_pose.position.x = lx
        left_pose.position.y = ly
        left_pose.position.z = lz

        left_pose.orientation.w = 1.0

        bv = BoundingVolume()
        bv.primitives.append(sphere)
        bv.primitive_poses.append(left_pose)

        left_pos.constraint_region = bv
        left_pos.weight = 1.0

        left_constraint.position_constraints.append(left_pos)

        # =================================================
        # RIGHT ARM CONSTRAINT
        # =================================================

        right_constraint = Constraints()

        right_pos = PositionConstraint()

        right_pos.header.frame_id = "world"
        right_pos.link_name = "right_panda_hand"

        sphere2 = SolidPrimitive()
        sphere2.type = SolidPrimitive.SPHERE
        sphere2.dimensions = [0.01]

        right_pose = Pose()
        right_pose.position.x = rx
        right_pose.position.y = ry
        right_pose.position.z = rz

        right_pose.orientation.w = 1.0

        bv2 = BoundingVolume()
        bv2.primitives.append(sphere2)
        bv2.primitive_poses.append(right_pose)

        right_pos.constraint_region = bv2
        right_pos.weight = 1.0

        right_constraint.position_constraints.append(right_pos)

        # =================================================
        # ADD GOAL CONSTRAINTS
        # =================================================

        request.goal_constraints.append(left_constraint)
        request.goal_constraints.append(right_constraint)

        # =================================================
        # SEND GOAL
        # =================================================

        self.get_logger().info("Planning trajectory...")

        future = self.move_group_client.send_goal_async(goal_msg)

        future.add_done_callback(self.goal_response_callback)

    # =====================================================
    # GOAL RESPONSE
    # =====================================================

    def goal_response_callback(self, future):

        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().warn("Plan rejected")
            self.busy = False
            return

        self.get_logger().info("Plan accepted")

        result_future = goal_handle.get_result_async()

        result_future.add_done_callback(self.result_callback)

    # =====================================================
    # TRAJECTORY RESULT
    # =====================================================

    def result_callback(self, future):

        result = future.result().result

        traj = result.planned_trajectory.joint_trajectory

        if len(traj.points) == 0:
            self.get_logger().warn("Empty trajectory")
            self.busy = False
            return

        self.get_logger().info(
            f"Publishing {len(traj.points)} trajectory points"
        )

        # =================================================
        # STREAM TRAJECTORY TO MUJOCO
        # =================================================

        for point in traj.points:

            joint_map = dict(zip(traj.joint_names, point.positions))

            msg = Float64MultiArray()

            # 16 element output
            msg.data = [

                # LEFT ARM
                joint_map.get("left_panda_joint1", 0.0),
                joint_map.get("left_panda_joint2", 0.0),
                joint_map.get("left_panda_joint3", 0.0),
                joint_map.get("left_panda_joint4", 0.0),
                joint_map.get("left_panda_joint5", 0.0),
                joint_map.get("left_panda_joint6", 0.0),
                joint_map.get("left_panda_joint7", 0.0),
                0.02,

                # RIGHT ARM
                joint_map.get("right_panda_joint1", 0.0),
                joint_map.get("right_panda_joint2", 0.0),
                joint_map.get("right_panda_joint3", 0.0),
                joint_map.get("right_panda_joint4", 0.0),
                joint_map.get("right_panda_joint5", 0.0),
                joint_map.get("right_panda_joint6", 0.0),
                joint_map.get("right_panda_joint7", 0.0),
                0.02,
            ]

            self.pub.publish(msg)

            time.sleep(0.03)

        self.busy = False

        self.get_logger().info("Trajectory complete")


# =========================================================
# MAIN
# =========================================================

def main(args=None):

    rclpy.init(args=args)

    node = DualArmMovePlanner()

    rclpy.spin(node)

    node.destroy_node()

    rclpy.shutdown()


if __name__ == "__main__":
    main()