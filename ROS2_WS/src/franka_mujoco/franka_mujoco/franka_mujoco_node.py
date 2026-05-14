import rclpy
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray
from ament_index_python.packages import get_package_share_directory
import os

import mujoco
import mujoco.viewer


class DualPandaNode(Node):

    def __init__(self):
        super().__init__('dual_panda_node')

        self.get_logger().info("Loading MuJoCo dual Panda model...")

        # Load MuJoCo model
        pkg_path = get_package_share_directory('franka_mujoco')
        xml_path = os.path.join(pkg_path, 'franka_emika_panda', 'dual_arm_scene.xml')
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        # self.model = mujoco.MjModel.from_xml_path("/home/ganesh/Desktop/ROS2_WS/franka_emika_panda/dual_arm_scene.xml")

        self.data = mujoco.MjData(self.model)

        # Open Mujoco viewer
        self.viewer = mujoco.viewer.launch_passive( self.model, self.data)
        with self.viewer.lock():
            self.viewer.cam.type      = mujoco.mjtCamera.mjCAMERA_FREE
            self.viewer.cam.azimuth   = 90
            self.viewer.cam.elevation = -5
            self.viewer.cam.distance  = 2.2
            self.viewer.cam.lookat[:] = [0, 0, 0.5]

        # Retrieve number of actuators
        self.nu = self.model.nu

        self.get_logger().info(f"Detected actuators: {self.nu}")

        # Current command buffer
        self.target_ctrl = [0.0] * self.nu

        # ROS2 subscriber
        self.subscription = self.create_subscription(Float64MultiArray, 'joint_target', self.joint_target_callback, 10)

        # Simulation timer (100 Hz), updates Mujoco window every 0.01 seconds
        self.timer = self.create_timer(0.01, self.update_sim)

    ##########################################
    #### JOINT TARGET SUBSCRIBER CALLBACK ####
    ##########################################
    def joint_target_callback(self, msg):

        n = min(len(msg.data), self.nu)

        for i in range(n):
            self.target_ctrl[i] = msg.data[i]

        self.get_logger().info(f"Received joint_target ({n} values)")

    ###########################
    #### UPDATE SIMULATION ####
    ###########################
    def update_sim(self):

        #### Apply latest received command
        for i in range(self.nu):
            self.data.ctrl[i] = self.target_ctrl[i]

        # Update physics step
        mujoco.mj_step(self.model, self.data)

        # Refresh Mujoco viewer
        self.viewer.sync()

#########################
#### MAIN FUNCTION ######
#########################
def main(args=None):

    rclpy.init(args=args)
    node = DualPandaNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()