# Robot Arm Simulation and Kinematics Validation

Validates NumPy forward and inverse kinematics of a 2-link planar arm
against the MuJoCo simulator, and uses SciPy least-squares to estimate
link lengths from noisy end-effector measurements (system identification).

## Project structure
| File | Purpose |
|---|---|
| `two_link.xml` | MuJoCo model of the 2-link arm (L1 = 0.5 m, L2 = 0.3 m) |
| `kinematics.py` | NumPy forward/inverse kinematics and a MuJoCo wrapper |
| `evaluate.py` | Seeded benchmark: FK vs MuJoCo and IK round trip over 1,000 random poses |
| `fault_injection.py` | Shows a degree/radian mix-up is caught as a large error |
| `sysid.py` | Estimates link lengths from simulated noisy measurements |
| `test_kinematics.py` | pytest test for the IK round trip |

## How to run
```
pip install -r requirements.txt
python evaluate.py
python fault_injection.py
python sysid.py
pytest
```

## Results

### Kinematics validation (seed 0, 1,000 random poses)
| Check | Max error |
|---|---|
| FK: NumPy vs MuJoCo end-effector position | 2.56e-16 m |
| IK round trip: FK(IK(FK(q))) vs FK(q) | 3.61e-16 m |

Both errors are at floating-point precision, so the NumPy model and the
MuJoCo model agree on the arm geometry. `evaluate.py` fails with an
assertion error if either error exceeds 1e-9 m.

### System identification
| Quantity | Value |
|---|---|
| True link lengths (simulated "real" arm) | 0.512 m, 0.297 m |
| Nominal link lengths used by the simulation | 0.500 m, 0.300 m |
| Estimated link lengths after fitting | 0.5119 m, 0.2970 m |
| End-effector RMS error before fit | 8.58 mm |
| End-effector RMS error after fit | 1.05 mm |

The remaining 1.05 mm matches the 1 mm of Gaussian noise added to the
measurements, so the fit recovers the true lengths up to measurement noise.

## Notes and limitations
- The "real arm" in `sysid.py` is **simulated** (different link lengths
  plus noise). It was built to practise the method before using real
  hardware data, not to claim hardware results.
- The arm is planar with two revolute joints. It has no dynamics, contact
  or sensor models yet.
- The IK round-trip test samples elbow-up configurations away from the
  singularity at q2 = 0.

## Possible extensions
- Add a 6-DOF arm model and compare against the simulator
- Fit joint offsets as well as link lengths
- Run the same checks against real hardware logs