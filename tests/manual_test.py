import sys
import os
import numpy as np

# Add root to path
sys.path.append(os.getcwd())

try:
    from src.utils import lla_to_eci, eci_to_enu, R_EARTH
    from src.environment import get_atmosphere, get_gravity
except ImportError as e:
    print(f"Import Error: {e}")
    print(f"Current Path: {sys.path}")
    sys.exit(1)

def test_lla_to_eci_at_equator():
    print("Testing LLA to ECI...")
    r = lla_to_eci(0, 0, 0)
    expected = np.array([6378137.0, 0, 0])
    if np.allclose(r, expected, atol=1.0):
        print("PASS")
    else:
        print(f"FAIL. Got {r}, Expected {expected}")

def test_eci_to_enu_origin():
    print("Testing ECI to ENU...")
    ref_lla = (0, 0, 0)
    r_ref = lla_to_eci(*ref_lla)
    r_target = r_ref + np.array([0, 100, 0])
    enu = eci_to_enu(r_target, r_ref, 0, 0)
    expected = np.array([100, 0, 0])
    if np.allclose(enu, expected, atol=1e-5):
        print("PASS")
    else:
        print(f"FAIL. Got {enu}, Expected {expected}")

def test_atmosphere_sea_level():
    print("Testing Atmosphere...")
    env = get_atmosphere(0)
    if np.isclose(env['rho'], 1.225):
        print("PASS (Density)")
    else:
        print(f"FAIL (Density). Got {env['rho']}")

if __name__ == "__main__":
    test_lla_to_eci_at_equator()
    test_eci_to_enu_origin()
    test_atmosphere_sea_level()
