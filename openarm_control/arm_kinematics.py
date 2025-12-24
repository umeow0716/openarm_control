import os.path

import numpy as np
import pinocchio as pin

from numpy.typing import NDArray
from scipy.spatial.transform import Rotation as R

from pink import Configuration, FrameTask, solve_ik

from ament_index_python.packages import get_package_share_directory

class ArmKinematics:
    def __init__(self, end_effector_name: str):
        # 建立模型與資料
        package_dir = get_package_share_directory('openarm_control')
        model_dir   = os.path.join(package_dir, 'model')
        mesh_dir    = os.path.join(model_dir,   'meshes')
        
        urdf_file   = os.path.join(model_dir, 'openarm_description.urdf')
        
        self.model, self.collision_model, self.visual_model = pin.buildModelsFromUrdf(
            urdf_file,
            package_dirs=[
                mesh_dir
            ]
        )
        self.data = self.model.createData()
        self.ee_id = self.model.getFrameId(end_effector_name)
        
        self.end_effector_name = end_effector_name
        
        self.ik_cfg = Configuration(
            model=self.model,
            data=self.model.createData(),
            q=np.zeros(self.model.nq, dtype=np.float32),
        )
    
    def solve_ik(self, q0: NDArray[np.float32], target_pose: pin.SE3, dt=1e-2, max_iter=20, return_iter=False):
        self.ik_cfg.update(q0)
        
        task = FrameTask(
            frame=self.end_effector_name,
            position_cost=8.0,
            orientation_cost=2.0
        )
        task.set_target(target_pose)
        
        for _ in range(max_iter):
            pin.forwardKinematics(self.model, self.data, self.ik_cfg.q)
            pin.updateFramePlacements(self.model, self.data)
            
            oMf = self.data.oMf[self.ee_id]
            err = pin.log6(target_pose.inverse() * oMf).vector
            
            pos_err = np.linalg.norm(err[:3])
            ori_err = np.linalg.norm(err[3:])
            
            # 收斂判斷
            if (pos_err < 1e-4) and (ori_err < np.deg2rad(0.5)):
                q = self.ik_cfg.q.copy()
                print(f'iter: {_}')
                q[6] = 0.0
                if return_iter:
                    return q, _
                return q
            
            velocity = solve_ik(self.ik_cfg, [task], dt, 'daqp')
            self.ik_cfg.integrate_inplace(velocity, dt)

        # 若 20 次仍未收斂
        if return_iter:
            return self.ik_cfg.q.copy(), _
        return self.ik_cfg.q.copy()

    def compute_gravity(self, q: NDArray[np.float32]) -> NDArray[np.float32]:
        tau = pin.computeGeneralizedGravity(self.model, self.data, q)
        return tau