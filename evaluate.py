import numpy as np, pandas as pd
from kinematics import fk_numpy, ik_numpy, MujocoArm

SEED, N = 0, 1000
rng = np.random.default_rng(SEED)
arm = MujocoArm()

rows = []
for i in range(N):
    q1 = rng.uniform(-np.pi, np.pi)
    q2 = rng.uniform(0.1, 3.0)          # elbow-up, away from singularity
    p_np = fk_numpy(q1, q2)
    p_mj = arm.fk(q1, q2)
    r1, r2 = ik_numpy(p_np[0], p_np[1])
    p_rt = fk_numpy(r1, r2)
    rows.append({
        "q1": q1, "q2": q2,
        "fk_err_m": np.linalg.norm(p_np - p_mj),
        "ik_roundtrip_err_m": np.linalg.norm(p_np - p_rt),
    })

df = pd.DataFrame(rows)
df.to_csv("results.csv", index=False)
print(df[["fk_err_m", "ik_roundtrip_err_m"]].describe())
assert df.fk_err_m.max() < 1e-9, "FK mismatch between NumPy and MuJoCo"
assert df.ik_roundtrip_err_m.max() < 1e-9, "IK round trip failed"
print("PASS: seed", SEED, "N", N)