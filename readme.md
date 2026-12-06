# Robot Arm Simulation and Kinematics Validation

Validates NumPy forward/inverse kinematics of a 2-link arm against MuJoCo,
and fits link lengths with SciPy system identification.

## How to run
```
pip install -r requirements.txt
python evaluate.py
python fault_injection.py
python sysid.py
pytest
```

## Results (seed 0, 1000 poses)
| Check | Result |
|---|---|
| Max FK error, NumPy vs MuJoCo | (your number) m |
| Max IK round-trip error | (your number) m |
| Sysid RMS error before fit | (your number) mm |
| Sysid RMS error after fit | (your number) mm |

## Note
The "real arm" in sysid.py is simulated (different link lengths plus
noise), used to practise the method before using real hardware data.