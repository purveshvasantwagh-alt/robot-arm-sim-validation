import numpy as np
from scipy.optimize import least_squares

rng = np.random.default_rng(1)
TRUE = np.array([0.512, 0.297])           # simulated "real" link lengths
NOMINAL = np.array([0.5, 0.3])            # what the sim assumes

def fk(L, q1, q2):
    x = L[0]*np.cos(q1) + L[1]*np.cos(q1+q2)
    y = L[0]*np.sin(q1) + L[1]*np.sin(q1+q2)
    return np.stack([x, y], axis=1)

q1 = rng.uniform(-np.pi, np.pi, 200)
q2 = rng.uniform(0.1, 3.0, 200)
measured = fk(TRUE, q1, q2) + rng.normal(0, 0.001, (200, 2))   # 1 mm noise

def residual(L):
    return (fk(L, q1, q2) - measured).ravel()

before = np.sqrt(np.mean(residual(NOMINAL)**2))
fit = least_squares(residual, NOMINAL)
after = np.sqrt(np.mean(residual(fit.x)**2))
print("Estimated lengths:", fit.x)
print(f"RMS error before: {before*1000:.2f} mm, after: {after*1000:.2f} mm")