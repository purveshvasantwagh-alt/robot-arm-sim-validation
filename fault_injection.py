import numpy as np
from kinematics import fk_numpy, MujocoArm

arm = MujocoArm()
q_deg = (30.0, 45.0)                      # degrees passed by mistake
bad = fk_numpy(*q_deg)                    # treated as radians
good = arm.fk(np.deg2rad(30), np.deg2rad(45))
print("Unit mismatch error (m):", np.linalg.norm(bad - good))