import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64MultiArray
from moveit_msgs.srv import GetPositionIK
from moveit_msgs.msg import CollisionObject

from shape_msgs.msg import SolidPrimitive
from geometry_msgs.msg import Pose

import numpy as np
import time


class MoveItDualIK(Node):

    def __init__(self):

        super().__init__('moveit_dual_ik_node')

        self.get_logger().info("Dual IK Node Started")

        ### /compute_ik service client
        self.compute_ik_cli = self.create_client(GetPositionIK, '/compute_ik')

        while not self.compute_ik_cli.wait_for_service(timeout_sec=1.0):
            self.get_logger().info(
                'Waiting for /compute_ik service...'
            )

        self.get_logger().info("Connected to IK service")

        ### /ee_target subscriber
        ### expects [lx, ly, l_grip,l_theta rx, ry, r_grip,r_theta] from perception node
        self.ee_sub = self.create_subscription(Float64MultiArray, '/ee_target', self.ee_target_callback, 10)
        
        ### /joint_target publisher
        ### publishes IK joint values to Mujoco Node
        self.joint_target_pub = self.create_publisher(Float64MultiArray, '/joint_target', 10)

        
        ### /collision_object publisher
        self.scene_pub = self.create_publisher(CollisionObject, '/collision_object', 10)
        ### add floor to the Moveit IK scene
        self.add_floor()

        ###3 Initialise joint values
        self.l_grip = 0
        self.r_grip = 0
        self.l_theta = 0
        self.r_theta = 0
        self.left_current_joints = [0.0] * 7
        self.right_current_joints = [0.0] * 7

        self.request_in_progress = False


    ############################
    #### EE TARGET CALLBACK ####
    ############################
    def ee_target_callback(self, msg):

        ### Verify if all expected values are present
        if len(msg.data) != 8:
            self.get_logger().warn( "Expected [lx,ly,l_grip,l_theta,rx,ry,r_grip,r_theta]" )
            return

        if self.request_in_progress:
            return

        self.request_in_progress = True

        ly, lz, self.l_grip, self.l_theta, ry, rz, self.r_grip, self.r_theta = msg.data
        self.l_theta = round(self.l_theta,2)
        self.r_theta = round(self.r_theta,2)
        lx, rx = 0.5, 0.5

        self.get_logger().info(
            f"Received target: {msg.data}"
        )

        #################################
        ###### LEFT ARM IK REQUEST ######
        #################################
        left_req = GetPositionIK.Request()
        left_req.ik_request.group_name = "panda_arm"
        left_req.ik_request.pose_stamped.header.frame_id = "world"\
        

        ### Left End Effector Position
        left_req.ik_request.pose_stamped.pose.position.x = lx
        left_req.ik_request.pose_stamped.pose.position.y = ly
        left_req.ik_request.pose_stamped.pose.position.z = lz

        ### Left Gripper Orientation limited to facing downwards
        left_req.ik_request.pose_stamped.pose.orientation.x = 1.0
        left_req.ik_request.pose_stamped.pose.orientation.y = -0.383
        left_req.ik_request.pose_stamped.pose.orientation.z = 0.0
        left_req.ik_request.pose_stamped.pose.orientation.w = 0.0

        ### Current State of Left Arm Joints
        left_req.ik_request.robot_state.joint_state.name = [
            "panda_joint1",
            "panda_joint2",
            "panda_joint3",
            "panda_joint4",
            "panda_joint5",
            "panda_joint6",
            "panda_joint7",
        ]

        left_req.ik_request.robot_state.joint_state.position = (self.left_current_joints)
        left_req.ik_request.timeout.sec = 1

        #################################
        ###### RIGHT ARM IK REQUEST ######
        #################################
        right_req = GetPositionIK.Request()
        right_req.ik_request.group_name = "panda_arm"
        right_req.ik_request.pose_stamped.header.frame_id = "world"

        ### Right End Effector Positiom
        right_req.ik_request.pose_stamped.pose.position.x = rx
        right_req.ik_request.pose_stamped.pose.position.y = ry
        right_req.ik_request.pose_stamped.pose.position.z = rz

        ### Right Gripper Orientation limited to facing downwards
        right_req.ik_request.pose_stamped.pose.orientation.x = 1.0
        right_req.ik_request.pose_stamped.pose.orientation.y = -0.383
        right_req.ik_request.pose_stamped.pose.orientation.z = 0.0
        right_req.ik_request.pose_stamped.pose.orientation.w = 0.0

        ### Current State of Right Arm Joints
        right_req.ik_request.robot_state.joint_state.name = [
            "panda_joint1",
            "panda_joint2",
            "panda_joint3",
            "panda_joint4",
            "panda_joint5",
            "panda_joint6",
            "panda_joint7",
        ]

        right_req.ik_request.robot_state.joint_state.position = (
            self.right_current_joints
        )
        right_req.ik_request.timeout.sec = 1

        

        ##### Calling /compute_ik service for Left Arm
        left_future = self.compute_ik_cli.call_async(left_req)

        left_future.add_done_callback(lambda f: self.left_ik_callback(f, right_req))


    ############################
    #### LEFT IK CALLBACK ####
    ############################
    def left_ik_callback(self, future, right_req):

        try:
            left_res = future.result()

        except Exception as e:

            self.get_logger().error(f"Left IK service failed: {e}")
            self.request_in_progress = False
            return

        self.get_logger().info(f"Left IK result: {left_res.error_code.val}")

        if left_res.error_code.val != 1:
            self.get_logger().error("Left IK invalid")
            self.request_in_progress = False
            return

        
        ### Extract joint value from IK result
        left_joint_map = dict(zip(left_res.solution.joint_state.name, left_res.solution.joint_state.position))
        left_joints = [
            left_joint_map["panda_joint1"],
            left_joint_map["panda_joint2"],
            left_joint_map["panda_joint3"],
            left_joint_map["panda_joint4"],
            left_joint_map["panda_joint5"],
            left_joint_map["panda_joint6"],
            self.l_theta,                       # overwriting the 7th joint value with the theta value recieved from perception node
            # left_joint_map["panda_joint7"],
        ]

        self.get_logger().info(f"Left joints: {left_joints}")

        ##### Calling /compute_ik service for Right Arm
        right_future = self.compute_ik_cli.call_async(right_req)
        right_future.add_done_callback( lambda f: self.right_ik_callback(f, left_joints))

    ############################
    #### RIGHT IK CALLBACK #####
    ############################
    def right_ik_callback(self, future, left_joints):

        self.request_in_progress = False

        try:
            right_res = future.result()

        except Exception as e:
            self.get_logger().error(f"Right IK service failed: {e}")
            return

        self.get_logger().info( f"Right IK result: {right_res.error_code.val}")

        if right_res.error_code.val != 1:
            self.get_logger().error( "Right IK invalid")
            return

        ### Extract joint value from IK result
        right_joint_map = dict(zip(right_res.solution.joint_state.name,right_res.solution.joint_state.position))
        right_joints = [
            right_joint_map["panda_joint1"],
            right_joint_map["panda_joint2"],
            right_joint_map["panda_joint3"],
            right_joint_map["panda_joint4"],
            right_joint_map["panda_joint5"],
            right_joint_map["panda_joint6"],
            self.r_theta,                         # overwriting the 7th joint value with the theta value recieved from perception node
            # right_joint_map["panda_joint7"],
        ]


        self.get_logger().info(
            f"Right joints: {right_joints}"
        )

        #### Call smooth_move() function to publish the joint value received from IK in small steps
        self.smooth_move(left_joints, right_joints)

    ############################
    #### SMOOTH MOVEMENT #####
    ############################
    def smooth_move(self, left_target, right_target):

        left_current = np.array(self.left_current_joints)
        right_current = np.array(self.right_current_joints)

        left_target = np.array(left_target)
        right_target = np.array(right_target)

        steps = 20
        dt = 0.01

        for i in range(steps):

            alpha = (i + 1) / steps

            left_q = ( left_current + alpha * (left_target - left_current))
            right_q = ( right_current + alpha * (right_target - right_current))

            full_command = (
                # LEFT ARM
                list(left_q) + [self.l_grip]
                # RIGHT ARM
                + list(right_q) + [self.r_grip]
            )

            msg = Float64MultiArray()
            msg.data = full_command
            self.joint_target_pub.publish(msg)
            time.sleep(dt)

        self.left_current_joints = list(left_target)
        self.right_current_joints = list(right_target)

        self.get_logger().info( "Published dual-arm motion" )

    ############################
    #### FLOOR DEFINITION ######
    ############################
    def add_floor(self):

        obj = CollisionObject()
        obj.header.frame_id = "world"
        obj.id = "floor"
        primitive = SolidPrimitive()
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [4.0, 4.0, 0.02]
        pose = Pose()
        pose.position.z = -0.01
        obj.primitives.append(primitive)
        obj.primitive_poses.append(pose)
        obj.operation = CollisionObject.ADD
        self.scene_pub.publish(obj)
        self.get_logger().info("Floor added")

#########################
#### MAIN FUNCTION ######
#########################
def main():
    rclpy.init()
    node = MoveItDualIK()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()