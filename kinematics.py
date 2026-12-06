import numpy as np
import mujoco

L1, L2 = 0.5, 0.3

def fk_numpy(q1, q2):
    x = L1*np.cos(q1) + L2*np.cos(q1+q2)
    y = L1*np.sin(q1) + L2*np.sin(q1+q2)
    return np.array([x, y, 0.0])

def ik_numpy(x, y, elbow_up=True):
    c2 = (x**2 + y**2 - L1**2 - L2**2) / (2*L1*L2)
    c2 = np.clip(c2, -1.0, 1.0)
    s2 = np.sqrt(1 - c2**2) * (1 if elbow_up else -1)
    q2 = np.arctan2(s2, c2)
    q1 = np.arctan2(y, x) - np.arctan2(L2*s2, L1 + L2*c2)
    return q1, q2

class MujocoArm:
    def __init__(self, path="two_link.xml"):
        self.model = mujoco.MjModel.from_xml_path(path)
        self.data = mujoco.MjData(self.model)
        self.ee = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_SITE, "ee")

    def fk(self, q1, q2):
        self.data.qpos[:] = [q1, q2]
        mujoco.mj_forward(self.model, self.data)
        return self.data.site_xpos[self.ee].copy()