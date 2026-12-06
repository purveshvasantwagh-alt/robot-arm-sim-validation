import numpy as np
from kinematics import fk_numpy, ik_numpy

def test_roundtrip():
    p = fk_numpy(0.4, 1.0)
    q = ik_numpy(p[0], p[1])
    assert np.allclose(fk_numpy(*q), p, atol=1e-9)