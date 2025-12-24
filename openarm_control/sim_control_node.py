import os
import time
import rclpy
import numpy as np

import mujoco
import mujoco.viewer

from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory

def get_xml_path():
    share_dir = get_package_share_directory('openarm_control')
    return os.path.join(share_dir, 'model', 'openarm_description.xml')

class SimControlNode(Node):
    def __init__(self):
        super().__init__('sim_control_node')
        
        self.dt = 1 / 100.0

        self.sub = self.create_subscription(JointTrajectoryPoint, '/joint_command', self.joint_command_callback, 10)
        self.pub = self.create_publisher(JointState, '/joint_state', 10)

        self.model = mujoco.MjModel.from_xml_path(get_xml_path())
        self.data = mujoco.MjData(self.model)

        self.viewer = mujoco.viewer.launch_passive(self.model, self.data)

        self.q = np.zeros((self.model.nq), dtype=np.float32)

        self.control_timer = self.create_timer(self.dt, self.control_loop)
        self.timer = self.create_timer(self.dt, self.joint_state_publisher)
    
    def joint_command_callback(self, msg: JointTrajectoryPoint):
        for i, angle in enumerate(msg.positions):
            if i >= self.model.nq:
                break
            self.q[i] = angle
    
    def control_loop(self):
        if self.viewer.is_running():
            self.data.qpos[:] = self.q
            self.data.qvel[:] = 0.0
            self.data.qacc[:] = 0.0

            mujoco.mj_step(self.model, self.data)
            self.viewer.sync()
    
    def joint_state_publisher(self):
        msg = JointState()
        for angle, vel in zip(self.data.qpos, self.data.qvel):
            msg.position.append(angle)
            msg.velocity.append(vel)
        self.pub.publish(msg)

    
def main():
    rclpy.init()
    node = SimControlNode()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()